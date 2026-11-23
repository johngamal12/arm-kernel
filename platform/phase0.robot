*** Settings ***
Suite Setup       Setup
Suite Teardown    Teardown
Test Setup        Reset Emulation
Resource          ${RENODE_KEYWORDS}

*** Variables ***
${ROOT}           ${CURDIR}${/}..
# Overridden by tools/run_all.sh with the real addresses from `arm-none-eabi-nm` (they move when the code changes).
${TICKS_ADDR}     0x20000038
${CYC_ADDR}       0x2000003c
${TICKS_PER_S}    10000
${CLOCK_MHZ}      64

*** Keywords ***
Boot The Platform
    Execute Command    $repl=@${ROOT}/platform/stm32h747_amp.repl
    Execute Command    $m7_elf=@${ROOT}/CM7/build/DualCor_Test_CM7.elf
    Execute Command    $m4_elf=@${ROOT}/CM4/build/DualCor_Test_CM4.elf
    Execute Script     ${ROOT}/platform/ecu.resc

Read Word
    [Arguments]    ${address}
    ${raw}=    Execute Command    sysbus ReadDoubleWord ${address}
    ${n}=      Convert To Integer    ${raw.strip()}    base=16
    RETURN    ${n}

*** Test Cases ***
Both Cores Boot And Share SRAM3
    [Documentation]    GATE 1: the M7 writes 0xC0DEB007 to SRAM3 and the M4 reports it on USART2.
    Boot The Platform
    Create Terminal Tester    sysbus.usart2
    Start Emulation
    Wait For Line On Uart     SRAM3 Sync: PASS    timeout=5

SysTick Runs At The Programmed Rate
    [Documentation]    Compare two windows so the start-up time cancels out: 0.1 s must give TICKS_PER_S / 10 ticks.
    Boot The Platform
    Execute Command    emulation RunFor "0.1"
    ${t1}=    Read Word    ${TICKS_ADDR}
    Execute Command    emulation RunFor "0.1"
    ${t2}=    Read Word    ${TICKS_ADDR}
    ${expected}=    Evaluate    int(${TICKS_PER_S} * 0.1)
    ${delta}=       Evaluate    ${t2} - ${t1}
    Should Be True    abs(${delta} - ${expected}) <= 1    ticks in 0.1 s: ${delta}, expected ${expected}

DWT Counts At The Core Clock
    [Documentation]    CYCCNT is sampled at each tick, so compare it with the tick count: counts per tick = CLOCK_MHZ * 1e6 / TICKS_PER_S.
    Boot The Platform
    Execute Command    emulation RunFor "0.1"
    ${t1}=    Read Word    ${TICKS_ADDR}
    ${c1}=    Read Word    ${CYC_ADDR}
    Execute Command    emulation RunFor "0.1"
    ${t2}=    Read Word    ${TICKS_ADDR}
    ${c2}=    Read Word    ${CYC_ADDR}
    ${per_tick}=    Evaluate    (${c2} - ${c1}) / (${t2} - ${t1})
    ${expected}=    Evaluate    ${CLOCK_MHZ} * 1e6 / ${TICKS_PER_S}
    Should Be True    abs(${per_tick} - ${expected}) <= ${expected} * 0.01    DWT counts per tick: ${per_tick}, expected ${expected}
