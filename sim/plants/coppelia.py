"""The CoppeliaSim plant (SYN-7, phase 8): the same cart-pole as sim/plants/cartpole.py, with the physics done by CoppeliaSim.

The bridge does not change: this class implements the same adapter interface (reset / step / state, plus the extras the bridge
uses). Only the integration is replaced. Sensor noise, quantisation on the CAN grid, force saturation, the push disturbance and the
CTL-2 limits are inherited from CartPole, so a run with CoppeliaSim and a run with the Python plant differ in the physics engine only.

Lock-step: CoppeliaSim runs in stepping mode over the ZeroMQ remote API. One plant step = one `sim.step()` of the simulation time
step (1 ms). Nothing advances unless the bridge asks, so the emulated ECU, the CAN bus model and the physics share one clock.

Scene: built by `build_scene()` when the plant is reset, so no scene file has to be loaded and nothing can drift from the Python model.
    rail (static)  ->  slider (prismatic joint, along +x, free)  ->  cart (1 kg)  ->  hinge (revolute joint, about +y, free)  ->  pole
The pole is a uniform rod of length 2 l = 1 m and mass 0.1 kg standing on the hinge (centre of mass at l = 0.5 m, inertia m l^2 / 3 about
it, the same numbers as tools/lqr_design.Params). A joint angle theta > 0 leans the pole towards +x. The cart friction (b x_dot) and the
actuator force are applied as one force on the cart each step, so the joints themselves are free (no motor, no friction).

`client.require('sim')` is the only place CoppeliaSim is touched, so the adapter can be tested with a stand-in (sim/tests/test_coppelia_adapter.py)
and checked against the real program with tools/coppelia_check.py."""
import math
import time

from sim.plants.cartpole import CartPole, CartPoleConfig
from sim.plants.base import PlantState
from tools.lqr_design import G

NAMES = ("rt_rail", "rt_slider", "rt_cart", "rt_hinge", "rt_pole", "rt_target")     # aliases of the objects this module creates
MARKER_Y, MARKER_Z, MARKER_H = -0.16, 0.25, 0.40       # the target post stands beside the cart (it is 0.20 m wide), 0.40 m tall


def _num(v):
    """The remote API returns a list when a Lua function returns several values: take the first."""
    return float(v[0] if isinstance(v, (list, tuple)) else v)


class CoppeliaError(RuntimeError):
    pass


def connect(host="localhost", port=23000, timeout_s=10.0):
    """(client, sim) of a running CoppeliaSim (the ZeroMQ remote API server starts with the program, port 23000).
    Fails after timeout_s with a plain message when nothing answers, instead of waiting for ever."""
    try:
        import zmq
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    except ImportError as e:
        raise CoppeliaError("pip install coppeliasim-zmqremoteapi-client   (the ZeroMQ remote API client)") from e
    client = RemoteAPIClient(host, port)
    client.socket.setsockopt(zmq.LINGER, 0)
    client.socket.setsockopt(zmq.RCVTIMEO, int(timeout_s * 1000))
    try:
        sim = client.require("sim")
    except zmq.Again:
        client.socket.close()
        raise CoppeliaError(f"CoppeliaSim does not answer on {host}:{port} within {timeout_s:g} s. Start CoppeliaSim first "
                            f"(its ZeroMQ remote API server starts with the program) and check the port.") from None
    client.socket.setsockopt(zmq.RCVTIMEO, 60_000)      # a physics step answers in milliseconds; one minute means it is stuck
    return client, sim


class SceneHandles:
    def __init__(self, **h):
        self.__dict__.update(h)


def _try(log, what, fn, *a):
    """Optional settings differ a little between CoppeliaSim versions: keep going, remember what was not accepted."""
    try:
        return fn(*a)
    except Exception as e:          # the remote API raises a plain Exception with the Lua error text
        log.append(f"{what}: {e}")
        return None


def remove_scene(sim):
    """Delete the objects a previous run created (alias rt_*). Safe when there are none. The default scene (floor, camera, lights) stays."""
    mine = []
    for h in sim.getObjectsInTree(sim.handle_scene, sim.handle_all, 0):
        alias = sim.getObjectAlias(h)
        if isinstance(alias, (list, tuple)):
            alias = alias[0]
        if alias in NAMES:
            mine.append(h)
    if mine:
        sim.removeObjects(mine)


def build_scene(sim, cfg, log, marker=False):
    """Create the cart-pole in an empty or cleaned scene. The simulation must be stopped.
    marker: also an orange post (rt_target) that show runs move to where the controller is told to put the cart. It has no physics."""
    p = cfg.params
    pole_len = 2.0 * p.pole_com
    z_cart, z_hinge = 0.10, 0.15

    rail = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [3.4, 0.08, 0.04], 0)
    sim.setObjectAlias(rail, "rt_rail")
    sim.setObjectPosition(rail, sim.handle_world, [0.0, 0.0, z_cart - 0.07])
    sim.setObjectInt32Param(rail, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(rail, sim.shapeintparam_respondable, 0)

    # slider: a prismatic joint whose axis (local z) is turned onto +x; limits a little outside the +-1 m of CTL-2
    slider = sim.createJoint(sim.joint_prismatic_subtype, sim.jointmode_dynamic, 0, [0.06, 0.02])
    sim.setObjectAlias(slider, "rt_slider")
    sim.setObjectPosition(slider, sim.handle_world, [0.0, 0.0, z_cart])
    sim.setObjectOrientation(slider, sim.handle_world, [0.0, math.pi / 2, 0.0])
    sim.setJointInterval(slider, False, [-1.6, 3.2])
    sim.setObjectParent(slider, rail, True)

    cart = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [0.30, 0.20, 0.10], 0)
    sim.setObjectAlias(cart, "rt_cart")
    sim.setObjectPosition(cart, sim.handle_world, [0.0, 0.0, z_cart])
    sim.setObjectInt32Param(cart, sim.shapeintparam_static, 0)
    sim.setObjectInt32Param(cart, sim.shapeintparam_respondable, 0)
    sim.setShapeMass(cart, p.cart_mass)
    sim.setObjectParent(cart, slider, True)

    # hinge: a revolute joint whose axis (local z) is turned onto +y; a positive angle leans the pole towards +x
    hinge = sim.createJoint(sim.joint_revolute_subtype, sim.jointmode_dynamic, 0, [0.08, 0.02])
    sim.setObjectAlias(hinge, "rt_hinge")
    sim.setObjectPosition(hinge, sim.handle_world, [0.0, 0.0, z_hinge])
    sim.setObjectOrientation(hinge, sim.handle_world, [-math.pi / 2, 0.0, 0.0])
    sim.setJointInterval(hinge, False, [-math.pi, 2.0 * math.pi])
    sim.setObjectParent(hinge, cart, True)

    pole = sim.createPrimitiveShape(sim.primitiveshape_cylinder, [0.03, 0.03, pole_len], 0)
    sim.setObjectAlias(pole, "rt_pole")
    sim.setObjectPosition(pole, sim.handle_world, [0.0, 0.0, z_hinge + p.pole_com])
    sim.setObjectInt32Param(pole, sim.shapeintparam_static, 0)
    sim.setObjectInt32Param(pole, sim.shapeintparam_respondable, 0)
    sim.setShapeMass(pole, p.pole_mass)
    sim.setObjectParent(pole, hinge, True)

    # free joints: no motor, no friction (the cart friction is an explicit force in CoppeliaCartPole.step)
    for j in (slider, hinge):
        _try(log, "joint dynamic control mode free",
             lambda j=j: sim.setObjectInt32Param(j, sim.jointintparam_dynctrlmode, sim.jointdynctrl_free))
        _try(log, "joint motor off", lambda j=j: sim.setObjectInt32Param(j, sim.jointintparam_motor_enabled, 0))
    target = None
    if marker:
        target = _try(log, "target marker", _make_marker, sim)
    return SceneHandles(rail=rail, slider=slider, cart=cart, hinge=hinge, pole=pole, target=target)


def _make_marker(sim):
    post = sim.createPrimitiveShape(sim.primitiveshape_cylinder, [0.025, 0.025, MARKER_H], 0)
    sim.setObjectAlias(post, "rt_target")
    sim.setObjectPosition(post, sim.handle_world, [0.0, MARKER_Y, MARKER_Z])
    sim.setObjectInt32Param(post, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(post, sim.shapeintparam_respondable, 0)
    try:                                                          # the colour call differs between versions: a grey post is still a post
        sim.setShapeColor(post, None, sim.colorcomponent_ambient_diffuse, [1.0, 0.55, 0.10])
    except Exception:
        pass
    return post


class CoppeliaCartPole(CartPole):
    """CartPole with CoppeliaSim integrating the equations of motion. `sim` may be passed in (tests); otherwise it connects."""

    def __init__(self, config=CartPoleConfig(), sim=None, host="localhost", port=23000, marker=False):
        self._sim, self._client = sim, None
        self._marker, self._target_calls, self._target_drawn = marker, 0, None
        self._host, self._port = host, port
        self._h = None
        self._running = False
        self.setup_log = []                      # settings this CoppeliaSim version did not accept (see tools/coppelia_check.py)
        self.sim_dt = 1e-3
        super().__init__(config)

    # ---- connection and scene ----------------------------------------------------------
    def _connect(self):
        if self._sim is None:
            self._client, self._sim = connect(self._host, self._port)
        return self._sim

    def _stop(self, sim):
        try:
            sim.stopSimulation()
        except Exception:
            pass
        t0 = time.time()
        while sim.getSimulationState() != sim.simulation_stopped:
            if time.time() - t0 > 10:
                raise CoppeliaError("the simulation did not stop")
            time.sleep(0.01)
        self._running = False

    def reset(self, seed):
        super().reset(seed)                      # seeds the noise, initial state, counters, first measurement
        sim = self._connect()
        self.setup_log = []
        self._stop(sim)
        remove_scene(sim)
        _try(self.setup_log, "gravity", sim.setArrayParam, sim.arrayparam_gravity, [0.0, 0.0, -G])
        _try(self.setup_log, "simulation time step", sim.setFloatParam, sim.floatparam_simulation_time_step, self.sim_dt)
        _try(self.setup_log, "realtime off", sim.setBoolParam, sim.boolparam_realtime_simulation, False)
        self._h = build_scene(sim, self.cfg, self.setup_log, marker=self._marker)
        self._target_calls, self._target_drawn = 0, 0.0
        sim.setJointPosition(self._h.hinge, self.cfg.theta0)           # the initial lean; the sign is checked by tools/coppelia_check.py
        sim.setStepping(True)
        sim.startSimulation()
        self._running = True
        self._read()
        self._sense()

    def close(self):
        if self._sim is not None and self._running:
            try:
                self._stop(self._sim)
            except Exception:
                pass

    # ---- the adapter interface ----------------------------------------------------------
    def step(self, dt, u):
        if not math.isfinite(u):
            raise ValueError(f"actuator command {u!r}")
        sim, h, p = self._sim, self._h, self.cfg.params
        f = max(-p.force_limit, min(p.force_limit, u))
        if f != u:
            self.saturation_count += 1
        self.last_force = f
        n = max(1, round(dt / self.sim_dt))
        for _ in range(n):
            # one force on the cart: actuator + push - viscous friction. addForce acts for one simulation step only.
            sim.addForce(h.cart, [0.0, 0.0, 0.0], [f + self._disturbance - p.cart_friction * self._s[3], 0.0, 0.0])
            sim.step()
            self._read()
        self.t += dt
        self._sense()

    def set_target(self, x_ref):
        """Show runs: move the orange post to the cart position the controller is being asked for. Drawing only (no physics), and only every
        10th call, so it costs one extra remote call per 10 ms of simulated time. If the program refuses, the marker is dropped and the run goes on."""
        self._target_calls += 1
        if self._h is None or self._h.target is None or self._target_calls % 10 or abs(x_ref - self._target_drawn) < 5e-4:
            return
        try:
            self._sim.setObjectPosition(self._h.target, self._sim.handle_world, [x_ref, MARKER_Y, MARKER_Z])
            self._target_drawn = x_ref
        except Exception as e:
            self.setup_log.append(f"target marker move: {e}")
            self._h.target = None

    def _read(self):
        sim, h = self._sim, self._h
        th, thd = _num(sim.getJointPosition(h.hinge)), _num(sim.getJointVelocity(h.hinge))
        x, xd = _num(sim.getJointPosition(h.slider)), _num(sim.getJointVelocity(h.slider))
        self._s = (th, thd, x, xd)
        self.peak_theta = max(self.peak_theta, abs(th))
        self.peak_x = max(self.peak_x, abs(x))
