"""A stand-in for CoppeliaSim's `sim` API: the subset sim/plants/coppelia.py uses, with the cart-pole integrated by the repo's own
RK4 model from what the scene builder created (masses, joint axes from the Euler angles, the pole's centre of mass from the geometry).
It also enforces the rules the real program has: objects are created only while the simulation is stopped, addForce acts for one step,
step() needs stepping mode and a running simulation. It cannot prove that CoppeliaSim's physics agrees (tools/coppelia_check.py does that
on the real program), but it proves the adapter's bookkeeping: scene layout, axes, signs, force, friction, units."""
import math

from tools.lqr_design import Params, rk4_step


def _rot(euler):
    """Rotation matrix for single-axis Euler angles (alpha about x, beta about y, gamma about z, applied x then y then z)."""
    a, b, c = euler
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    rx = [[1, 0, 0], [0, ca, -sa], [0, sa, ca]]
    ry = [[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]]
    rz = [[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]]
    mm = lambda A, B: [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return mm(rx, mm(ry, rz))


class FakeSim:
    primitiveshape_cuboid, primitiveshape_cylinder = 0, 2
    joint_revolute_subtype, joint_prismatic_subtype = 10, 12
    jointmode_dynamic = 4
    shapeintparam_static, shapeintparam_respondable = 3003, 3004
    jointintparam_dynctrlmode, jointintparam_motor_enabled, jointdynctrl_free = 2000, 2001, 0
    arrayparam_gravity, floatparam_simulation_time_step, boolparam_realtime_simulation = 1, 2, 3
    handle_world, handle_scene, handle_all = -1, -9, -2
    simulation_stopped, simulation_advancing = 0, 8

    def __init__(self, reject=()):
        self.objs, self._next = {}, 100
        self.state = self.simulation_stopped
        self.stepping = False
        self.dt, self.gravity = 1e-3, [0.0, 0.0, -9.81]
        self.forces = {}
        self.t = 0.0
        self.step_calls = self.add_force_calls = 0
        self.reject = set(reject)           # names of calls that raise (an older CoppeliaSim without them)
        self._state = None
        self.objs[1] = dict(alias="Floor", type="shape", parent=None)

    # ---- helpers
    def _new(self, **kw):
        assert self.state == self.simulation_stopped, "objects can only be created while the simulation is stopped"
        self._next += 1
        self.objs[self._next] = dict(parent=None, pos=[0, 0, 0], euler=[0, 0, 0], mass=None, static=False, respondable=True, **kw)
        return self._next

    def _check(self, name):
        if name in self.reject:
            raise Exception(f"{name}: not available in this version")

    # ---- scene
    def createPrimitiveShape(self, kind, sizes, options):
        return self._new(type="shape", kind=kind, sizes=list(sizes), alias=None)

    def createJoint(self, kind, mode, options, sizes=None, *rest):
        return self._new(type="joint", kind=kind, mode=mode, alias=None, interval=None, pos_q=0.0)

    def setObjectAlias(self, h, a): self.objs[h]["alias"] = a
    def getObjectAlias(self, h, options=0): return self.objs[h]["alias"]
    def getObjectsInTree(self, root, kind, opt): return list(self.objs)
    def removeObjects(self, hs, delayed=False):
        assert self.state == self.simulation_stopped
        for h in hs:
            self.objs.pop(h, None)
    def setObjectPosition(self, h, rel, pos):
        assert rel == self.handle_world
        self.objs[h]["pos"] = list(pos)
    def setObjectOrientation(self, h, rel, eul):
        assert rel == self.handle_world
        self.objs[h]["euler"] = list(eul)
    def setObjectParent(self, h, parent, keep): self.objs[h]["parent"] = parent
    def setObjectInt32Param(self, h, which, v):
        self._check("setObjectInt32Param:%d" % which)
        o = self.objs[h]
        if which == self.shapeintparam_static: o["static"] = bool(v)
        elif which == self.shapeintparam_respondable: o["respondable"] = bool(v)
        else: o.setdefault("params", {})[which] = v
    def setJointInterval(self, h, cyclic, interval): self.objs[h]["interval"] = (cyclic, list(interval))
    def setShapeMass(self, h, m): self.objs[h]["mass"] = m
    def setArrayParam(self, which, v): self._check("setArrayParam"); self.gravity = list(v)
    def setFloatParam(self, which, v): self._check("setFloatParam"); self.dt = v
    def setBoolParam(self, which, v): self._check("setBoolParam")
    def setJointPosition(self, h, q):
        assert self.state == self.simulation_stopped
        self.objs[h]["pos_q"] = q

    # ---- run control
    def setStepping(self, on): self.stepping = bool(on)
    def getSimulationState(self): return self.state
    def stopSimulation(self): self.state = self.simulation_stopped
    def startSimulation(self):
        assert self.stepping, "stepping mode must be on before the simulation starts"
        by = {o["alias"]: (h, o) for h, o in self.objs.items()}
        (_, cart), (_, pole), (hh, hinge), (sh, slider) = by["rt_cart"], by["rt_pole"], by["rt_hinge"], by["rt_slider"]
        # the hierarchy the dynamics rely on
        assert by["rt_slider"][1]["parent"] == by["rt_rail"][0] and cart["parent"] == sh
        assert hinge["parent"] == by["rt_cart"][0] and pole["parent"] == hh
        assert self.objs[by["rt_rail"][0]]["static"] and not cart["static"] and not pole["static"]
        ax = lambda o: [r[2] for r in _rot(o["euler"])]            # a joint turns about its local z axis
        self.x_sign = ax(slider)[0]                                  # +1: the slider's positive direction is world +x
        self.th_sign = ax(hinge)[1]                                  # +1: the hinge's positive angle leans towards +x
        assert abs(abs(ax(slider)[0]) - 1) < 1e-9 and abs(abs(ax(hinge)[1]) - 1) < 1e-9, "joint axes are not along x / y"
        self.params = Params(cart_mass=cart["mass"], pole_mass=pole["mass"], pole_com=pole["pos"][2] - hinge["pos"][2], cart_friction=0.0)
        self._state = [self.th_sign * slider_q for slider_q in (hinge["pos_q"],)] + [0.0, self.x_sign * slider["pos_q"], 0.0]
        self.hinge_h, self.slider_h, self.cart_h = hh, sh, by["rt_cart"][0]
        self.state, self.t = self.simulation_advancing, 0.0

    def addForce(self, h, pos, force):
        assert self.state == self.simulation_advancing
        self.add_force_calls += 1
        f = self.forces.get(h, [0.0, 0.0, 0.0])
        self.forces[h] = [f[i] + force[i] for i in range(3)]

    def step(self):
        assert self.state == self.simulation_advancing and self.stepping
        self.step_calls += 1
        fx = self.forces.pop(self.cart_h, [0, 0, 0])[0] * self.x_sign
        s = tuple(self._state)
        self._state = list(rk4_step(s, fx, self.dt, self.params))
        self.t += self.dt

    # ---- readings (joint coordinates, so the sign conventions of the real program apply)
    def getJointPosition(self, h):
        th, _, x, _ = self._state
        return self.th_sign * th if h == self.hinge_h else self.x_sign * x
    def getJointVelocity(self, h):
        _, thd, _, xd = self._state
        return self.th_sign * thd if h == self.hinge_h else self.x_sign * xd
