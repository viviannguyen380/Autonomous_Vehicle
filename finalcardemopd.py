# EEC 195AB - Final Car Demo
# Function: Linear Regression for Line Detection and Deflection Angle Calculation
# Resolution: QQQVGA (80x60) for Robust Performance
# Team 5: Meghna De, Tias Ghosh, Jakub Nejedly, Vivian Nguyen

import sensor, image, time, pyb, math

ina = pyb.Pin("P8", pyb.Pin.OUT)
inb = pyb.Pin("P9", pyb.Pin.OUT)

SERVO_PIN = 4
MOTOR_PIN = 7

NONE = -1
BLUE = 0
GREEN = 1
RED = 2

roi = (0, 20, 80, 25)
roi_1 = (0, 26, 38, 22)
roi_2 = (42, 26, 38, 22)

angle_correct = 5

servo_right_us = 1000
servo_straight_us = 1500
servo_left_us = 2000

motor_reverse_us = 1400
motor_brake_us = 1500
motor_forward_us = 1600

motor_speed_max = 1670
motor_speed_min = 1610

STRAIGHTAWAY_SPEED = 34  # Increased speed for straightaways (was 20)
TURNING_SPEED = 21       # Safe speed for taking corners

k_pa = 1.4 #was 1.05 . 1.6
k_pc = 16 #was 27 . 20
k_da = 0.6 #was 0.2
k_dc = 1 # 1. 12

k_psa = 1.9
k_psc = 10
k_dsc = 2
k_dsa = 0.5

track_half_width = 40
curr_angle_us = 0
curr_center_us = 0

prev_angle_error_us = 0
prev_center_error = 0

a = 3

pwm_diff = (servo_left_us - servo_right_us) / 2

def set_pulse_us(channel, pulse_us):
    pwm_val = int(pulse_us * ticks_per_us)
    if pwm_val < 0:
        pwm_val = 0
    channel.pulse_width(pwm_val)

def set_leds(color):
    led_r.off()
    led_g.off()
    led_b.off()
    if color == BLUE: led_b.on()
    elif color == GREEN: led_g.on()
    elif color == RED: led_r.on()

timer = pyb.Timer(4, freq=10000)
timer2 = pyb.Timer(2, freq=100)
motor_pwm = timer.channel(1, pyb.Timer.PWM, pin=pyb.Pin("P7"), pulse_width_percent=10)
servo_pwm = timer2.channel(3, pyb.Timer.PWM, pin=pyb.Pin("P4"), pulse_width_percent=10)

ticks_per_us = timer2.source_freq() / ((timer2.prescaler() + 1) * 1000000)

sensor.reset()
sensor.set_pixformat(sensor.GRAYSCALE)
sensor.set_framesize(sensor.QQQVGA)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

clock = time.clock()

# Default to forward driving state
ina.on()
inb.off()

led_r = pyb.LED(1)
led_g = pyb.LED(2)
led_b = pyb.LED(3)

set_pulse_us(servo_pwm, servo_straight_us)

WHITE_THRESHOLD = (200, 255)

LEFT_LIMIT = 25
RIGHT_LIMIT = 55

loop_count = 0
csvPrint = ""

center = 40

x11 = 0
x12 = 0
y11 = 0
y12 = 0

x21 = 0
x22 = 0
y21 = 0
y22 = 0
servo_curr_us = servo_straight_us

motor_pwm.pulse_width_percent(TURNING_SPEED)

frame_count = 0

old_steering = -1

while True:
    turn_state = 0

    clock.tick()
    img = sensor.snapshot()

    center_1 = 0
    center_2 = 0

    line_1 = img.get_regression([WHITE_THRESHOLD], roi=roi_1, robust=True, pixels_threshold=7)
    line_2 = img.get_regression([WHITE_THRESHOLD], roi=roi_2, robust=True, pixels_threshold=7)

    img.draw_rectangle(0, 23, 38, 22)
    img.draw_rectangle(42, 23, 38, 22)

    angle_1 = 0
    angle_2 = 0
    if line_1:
        img.draw_line(line_1.line(), color=0)
        angle_1 = line_1.theta()
        if angle_1 > 90:
            angle_1 -= 180
    if line_2:
        img.draw_line(line_2.line(), color=0)
        angle_2 = line_2.theta()
        if angle_2 > 90:
            angle_2 -= 180

    if line_1:
        x11, x12 = line_1.x1(), line_1.x2()
        y11, y12 = line_1.y1(), line_1.y2()
        if x11 == x12:
            center_1 = x11
        else:
            m1 = (y12 - y11) / (x12 - x11)
            b1 = y11 - m1 * x11
            center_1 = (32 - b1) / m1

    if line_2:
        x21, x22 = line_2.x1(), line_2.x2()
        y21, y22 = line_2.y1(), line_2.y2()
        if x21 == x22:
            center_2 = x21
        else:
            m2 = (y22 - y21) / (x22 - x21)
            b2 = y21 - m2 * x21
            center_2 = (32 - b2) / m2

    # MOTOR STATE & BRAKING LOGIC
    if line_1 and line_2:
        # Straightaway detected! Set to full forward drive
        average_angle = (angle_1 + angle_2) / 2
        center = (center_1 + center_2) / 2
        print("Line 1 and Line 2 - Driving Fast")

    elif line_1:
        # Entering a turn (lost right line) -> Engage active brake briefly, then cruise
        turn_state = 1
        average_angle = angle_1 + angle_correct
        center = center_1 + track_half_width
        print("Line 1 Only - Braking to Turn Speed")

    elif line_2:
        turn_state = 1

        # Resume forward movement at safe turning speed
        average_angle = angle_2 - angle_correct
        center = center_2 - track_half_width
        print("Line 2 Only - Braking to Turn Speed")

    else:
        # Total line loss -> Hard Electronic Brake
        turn_state = -1
        ina.on()
        inb.on()
        average_angle = 0
        center = 40
        print("No line detected - EMERGENCY BRAKE")
        motor_pwm.pulse_width_percent(0)

    if -a < average_angle < a:
        average_angle = 0
    if average_angle < -55:
        average_angle = -55
    elif average_angle > 55:
        average_angle = 55
    print(f"Average Angle:{average_angle} ")

    current_angle_error_us = (pwm_diff / 90.0) * average_angle
    current_center_error = center - 40

    d_angle_error = current_angle_error_us - prev_angle_error_us
    d_center_error = current_center_error - prev_center_error

    angle_pd_output = (k_pa * current_angle_error_us) + (k_da * d_angle_error)
    servo_pd_output = (k_pc * current_center_error) + (k_dc * d_center_error)

    servo_curr_us = servo_straight_us - angle_pd_output - servo_pd_output

    prev_angle_error_us = current_angle_error_us
    prev_center_error = current_center_error

    if servo_curr_us < servo_right_us:
        servo_curr_us = servo_right_us
    elif servo_curr_us > servo_left_us:
        servo_curr_us = servo_left_us

    set_pulse_us(servo_pwm, servo_curr_us)

    if abs(1500 - servo_curr_us) > 110:
        turn_state = 1

    if turn_state == 0:
        frame_count = -1
        ina.on()
        inb.off()
        motor_pwm.pulse_width_percent(STRAIGHTAWAY_SPEED)
    elif turn_state == 1:
        if frame_count == -1:
            frame_count = 5
        if frame_count > 0:
            ina.on()
            inb.on()
            frame_count = frame_count - 1
            motor_pwm.pulse_width_percent(TURNING_SPEED)
        else:
            ina.on()
            inb.off()
            motor_pwm.pulse_width_percent(TURNING_SPEED)
    else:
        ina.on()
        inb.on()
        motor_pwm.pulse_width_percent(0)

    csvPrint = "%d, %d, %d," % (angle_pd_output, servo_pd_output, servo_curr_us)
    print("c1:", center_1, "c2:", center_2, "center:", center, "servo:", servo_curr_us)

    if (loop_count % 12) == 0:
        img.save("img%d.jpg" % loop_count, quality=80)
    with open("log.csv", "a") as f:
        f.write("%d, %d, %s\n" % (loop_count, clock.fps(), csvPrint))

    loop_count += 1
    if loop_count % 50 == 0:
        led_r.toggle()
