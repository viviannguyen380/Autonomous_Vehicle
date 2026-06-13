# EEC 195AB - Picnic Day Demo
# Function: Linear Regression for Line Detection and Deflection Angle Calculation
# Resolution: QQQVGA (80x60) for Robust Performance
# Team 5: Meghna De, Tias Ghosh, Jakub Nejedly, Vivian Nguyen

import sensor, image, time, pyb, math


# from lab 5
# timer setup
SERVO_PIN = 8
MOTOR_PIN = 7
# LED color globals
NONE = -1
BLUE = 0
GREEN = 1
RED = 2


roi = (0, 30, 80, 15)


# set pulse widths in us




servo_right_us = 1000
servo_straight_us = 1500
servo_left_us = 2000




motor_reverse_us = 1400
motor_brake_us = 1500
motor_forward_us = 1600


motor_speed_max = 1680
motor_speed_min = 1612


# tolerance variables for turning (edit these based on sensitivity)


# k is the turn fine-tuning constant
# for now, we will swivel between 1000-2000 rft6i9klkus
# larger k means larger turning
k_pa = 1.6


k_pc = 19.80 #was 19.8


k_da = 0.3


k_dc = 2.7


k_psa = 1.9

k_psc = 7

k_dsc = 2

k_dsa = 0.5

curr_angle_us = 0
curr_center_us = 0


prev_angle_us = 0
prev_center_us = 0


# a is the clamping angle - car will default to fully straight within -a<angle<a
# in degrees
a = 3


# pwm_diff is the difference between left and right bounds of turning /2
pwm_diff = (servo_left_us - servo_right_us)/2 #default:1900-1100=800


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




timer = pyb.Timer(4, freq=100)
motor_pwm = timer.channel(1, pyb.Timer.PWM, pin=pyb.Pin("P7"), pulse_width_percent=15)
servo_pwm = timer.channel(2, pyb.Timer.PWM, pin=pyb.Pin("P8"), pulse_width_percent=15)


ticks_per_us = timer.source_freq() / ((timer.prescaler() + 1) * 1000000)


# 1. Sensor Setup
sensor.reset()
sensor.set_pixformat(sensor.GRAYSCALE)
sensor.set_framesize(sensor.QQQVGA) # 80x60 required for Robust Linear Regression
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
#sensor.skip_frames(time=2000)


clock = time.clock()


# 2. LED Initialization :)
led_r = pyb.LED(1) # Red (Right)
led_g = pyb.LED(2) # Green (Center)
led_b = pyb.LED(3) # Blue (Left)


# initialization for servo (straight, stationary)
set_pulse_us(servo_pwm, servo_straight_us)
set_pulse_us(motor_pwm, motor_brake_us)


# preparation time to put the car down before it starts moving, remove in real test!
#time.sleep(5)


# 3. Parameters
# adjust white threshold after mounting
WHITE_THRESHOLD = (235, 255) # Threshold for 1" white strip


# QQQVGA Boundaries: 0-25 (Left), 26-55 (Center), 56-79 (Right)
LEFT_LIMIT = 25
RIGHT_LIMIT = 55


loop_count = 0
csvPrint = ""


#print("k_p= %0.1f, a= %d, pwm_diff= %d" % (k_pa, a, pwm_diff))


servo_curr_us = servo_straight_us


while True:
    clock.tick()
    img = sensor.snapshot()


    # Apply Robust Linear Regression
    # We threshold for the white line and use robust=True to ignore outliers
    line = img.get_regression([WHITE_THRESHOLD], roi = roi, robust =True, pixels_threshold = 2)
    img.draw_rectangle(0,30,80,15)


    if line:


        # Draw the detected line for visual verification
        img.draw_line(line.line(), color=127)
        # Calculate Deflection Angle
        # get_regression().theta() returns 0-179.
        # For a car traveling bottom-to-top, a vertical line is 0 or 180 degrees.
        angle = line.theta()
        if angle > 90:
            angle -= 180
        # Now: Negative = Left leaning, Positive = Right leaning


        # Determine if line is entirely in one-third of the frame
        x1, x2 = line.x1(), line.x2()
        center = x2

        if(line.y1() > line.y2()):
            center = x1

        region = NONE
        led_color = -1
        LEFT = 0
        MIDDLE = 1
        RIGHT = 2


        # find us pulse difference for angle turn
        servo_angle_us = (pwm_diff/90.0) * angle
        curr_angle_us = servo_angle_us


        servo_center_us = (center - 40)
        curr_center_us = servo_center_us

        difference_angle_us = curr_angle_us-prev_angle_us
        if difference_angle_us > 70:
            difference_angle_us = 70
        if difference_angle_us < -70:
            difference_angle_us = -70
        difference_center_us = curr_center_us-prev_center_us


        angle_error= k_pa*servo_angle_us + k_pc*servo_center_us + k_da*(difference_angle_us) + k_dc*(difference_center_us)
        servo_curr_us = servo_straight_us - angle_error

        cumulative_error=k_psa*abs(servo_angle_us) + k_psc*abs(servo_center_us) + k_dsa*abs(difference_angle_us) + k_dsc*abs(difference_center_us)
        motor_speed=motor_speed_max-cumulative_error

        csvPrint = "%d, %d, %d, %d"%(curr_angle_us, difference_angle_us, curr_center_us, difference_center_us)


        if servo_curr_us < servo_right_us:
            servo_curr_us = servo_right_us


        elif servo_curr_us > servo_left_us:
            servo_curr_us = servo_left_us


        if motor_speed < motor_speed_min:
            motor_speed = motor_speed_min

        csvPrint = csvPrint + ", %d, %d" % (servo_curr_us, motor_speed)


#here is the change- what value should we check for to make it go straight with highest speed if error is small
        if cumulative_error<30:
            servo_curr_us = servo_straight_us
            motor_speed = motor_speed_max

        set_pulse_us(servo_pwm, servo_curr_us)
        set_pulse_us(motor_pwm, motor_speed)
        prev_angle_us = curr_angle_us
        prev_center_us = curr_center_us
    #    print("Angle: %d, Region: NONE, FPS: %0.1f" % (angle, clock.fps()))
        print("Servo_curr_us= %d" % (servo_curr_us))


    else:
        # No line detected
        set_pulse_us(servo_pwm, servo_curr_us)
        set_pulse_us(motor_pwm, motor_brake_us)
        csvPrint = " NONE"
        #print("No line detected, FPS: %0.1f" % clock.fps())
    #if (loop_count % 10)== 0:
    #    img.save("img%d.jpg"%loop_count, quaility=80)
    with open("log.csv", "a") as f:
        f.write("%d, %d, %s\n" %(loop_count, clock.fps(), csvPrint))
    loop_count += 1
    if loop_count % 50 == 0:
        led_r.toggle()




