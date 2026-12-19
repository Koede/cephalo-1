"""Power/control/safety hand numbers for the hand-exo WIDEN power study.
Every input is tagged: L = looked up (URL in power.md), C = calc, G = guess."""
V_CELL = 3.7      # L nominal 1S LiPo
ETA_BOOST = 0.85  # G boost efficiency (matches drive.md)
V_MOT = 6.0       # L Pololu HP 6V micro gearmotor

def cell_amps(i_mot, v=V_MOT):
    return v * i_mot / ETA_BOOST / V_CELL

# --- peak currents -----------------------------------------------------
i_stall_cell = cell_amps(1.6)          # L 1.6 A stall
i_02Nm_cell = cell_amps(0.86)          # drive.md calc at 0.2 N.m
i_drv8830_cell = cell_amps(1.0)        # L DRV8830 1 A limit
servo_peak = 0.6                       # G micro servo stall ~0.5-0.7 A
led_peak = 12 * 0.020                  # G 12 WS2812 @ ~1/3 brightness
peak_worst = i_drv8830_cell + led_peak + 0.02  # spin interlocked vs servos
print(f"cell current: stall {i_stall_cell:.2f} A, 0.2Nm {i_02Nm_cell:.2f} A, DRV8830-limited {i_drv8830_cell:.2f} A")
print(f"worst concurrent peak (motor capped + LEDs + MCU) {peak_worst:.2f} A")

# --- 30 min session energy (mAh) -----------------------------------------
n_screw, t_screw, i_mot_avg = 20, 12.0, 0.40   # G 20 M3x10 at 100 rpm, avg 0.4 A motor
screws = n_screw * t_screw * cell_amps(i_mot_avg) / 3.6
deploys = 40 * 2 * 0.5 * 0.4 / 3.6             # G 40 out+in cycles, 0.4 A for 0.5 s each move
wraps = 10 * 2 * 0.5 * 0.4 / 3.6               # G 10 close+open cycles
servo_idle = 2 * 0.008 * 0.5 * 1000            # G 2 servos idle 8 mA, 0.5 h
mcu = 0.005 * 0.5 * 1000                       # G nRF52840 BLE connected avg 5 mA
leds = 0.040 * 0.5 * 1000                      # G LED 'arc' glow avg 40 mA
laser = 0.025 * (5/60) * 1000                  # G 25 mA laser, 5 min on
total = screws + deploys + wraps + servo_idle + mcu + leds + laser
for k, v in dict(screws=screws, deploys=deploys, wraps=wraps, servo_idle=servo_idle,
                 mcu=mcu, leds=leds, laser=laser, total=total).items():
    print(f"  {k:10s} {v:6.1f} mAh")
need = total / 0.8 / 0.8   # 80 % usable depth, 80 % ageing/cold margin
print(f"capacity needed for 30 min with margins: {need:.0f} mAh")
for cap, c_rate in [(350, 2), (300, 30), (500, 2), (1000, 2)]:
    print(f"  {cap} mAh @ {c_rate}C max {cap*c_rate/1000:.2f} A -> peak ok? {cap*c_rate/1000 >= peak_worst};"
          f" runtime {cap*0.8/total*30:.0f} min")

# --- thermal: motor stall heating (adiabatic, motor body) ----------------
m_mot, c_mot = 9.5, 0.45   # L mass; G effective c J/gK (steel/copper)
for t in (0.275, 2, 10):
    print(f"stall {t:5.3f} s at 9.6 W -> motor dT {9.6*t/(m_mot*c_mot):.1f} K")
loss_run = 6 * 0.86 * (1 - 0.40)  # G 40 % motor+gear eff at 0.2 N.m
print(f"running loss {loss_run:.1f} W; one 12 s screw -> dT {loss_run*12/(m_mot*c_mot):.1f} K adiabatic")
# continuous screwing: steady state with h*A
hA = 10 * (2*(10*12+10*25+12*25))*1e-6   # G h=10 W/m2K natural convection, motor surface
print(f"steady state at 100% duty: dT {loss_run/hA:.0f} K -> duty for <=8 K rise: {8*hA/loss_run*100:.0f} %")

# --- entanglement: hair on a 4 mm bit --------------------------------------
for T in (0.05, 0.2, 0.3):
    print(f"T {T} N.m on r=2 mm wrap -> hair tension {T/0.002:.0f} N")
for rpm in (100, 200):
    for ms in (20, 50, 100):
        print(f"stop in {ms} ms at {rpm} rpm -> {rpm/60*360*ms/1000:.0f} deg of bit turn")
