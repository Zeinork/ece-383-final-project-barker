import RPi.GPIO as GPIO
import time
import subprocess


def say_insult(schedule, audio_file):
    # **TUNE SOUND_DELAY TO ACCOUNT FOR BLUETOOTH LATENCY
    sound_delay = 0.2

    # INITIALIZING SERVO
    # Set GPIO numbering mode
    GPIO.setmode(GPIO.BOARD)
    # Set pin 11 as an output, and define as servo1 as PWM pin
    GPIO.setup(11,GPIO.OUT)
    servo = GPIO.PWM(11,50) # pin 11 for servo1, pulse 50Hz
    # Start PWM running, with value of 0 (pulse off)
    servo.start(0)

 
        
    audio_process = None
    try:
        audio_process = subprocess.Popen(["pw-play", audio_file])
        start_time = time.monotonic() + sound_delay
        for event_time, action in schedule:
            deadline = start_time + event_time
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            if action == "open":
                angle = 125
                servo.ChangeDutyCycle(2+(angle/18))
                # Command servo to open
                pass
            elif action == "close":
                angle = 165
                servo.ChangeDutyCycle(2+(angle/18))
                # Command servo to close
                pass
            else: 
                raise ValueError(f"Unknown action: {action}")
        return_code = audio_process.wait()
        if return_code != 0:
            raise subprocess.CalledProcessError(return_code, audio_process.args)
    
    finally:
        if audio_process is not None and audio_process.poll() is None:
            audio_process.terminate()
            audio_process.wait()
        #Clean things up at the end
        angle = 165
        servo.ChangeDutyCycle(2+(angle/18))
        time.sleep(0.5)
        print("Goodbye!")
    return

if __name__ == "__main__":
    insult_0_wav_schedule= [(0.17500000000000002, 'open'), (0.27, 'close'), (0.37, 'open'), (0.46, 'close'), (0.55, 'open'), (0.64, 'close'), (0.84, 'open'), (0.94, 'close'), (1.17, 'open'), (1.27, 'close'), (1.52, 'open'), (1.62, 'close'), (1.76, 'open'), (1.86, 'close'), (2.0700000000000003, 'open'), (2.16, 'close'), (2.25, 'open'), (2.34, 'close'), (2.4499999999999997, 'open'), (2.55, 'close'), (2.6799999999999997, 'open'), (2.78, 'close'), (3.02, 'open'), (3.12, 'close'), (3.28, 'open'), (3.38, 'close'), (3.6, 'open'), (3.7, 'close'), (4.0249999999999995, 'open'), (4.1, 'close'), (4.175, 'open'), (4.25, 'close'), (4.430000000000001, 'open'), (4.53, 'close'), (4.630000000000001, 'open'), (4.73, 'close'), (4.87, 'open'), (4.97, 'close'), (5.260000000000001, 'open'), (5.36, 'close'), (6.82, 'open'), (6.92, 'close'), (8.39, 'open'), (8.49, 'close'), (9.99, 'open'), (10.09, 'close'), (11.540000000000001, 'open'), (11.64, 'close'), (11.84, 'open'), (11.94, 'close'), (12.274999999999999, 'open'), (12.34, 'close'), (12.405000000000001, 'open'), (12.47, 'close'), (12.610000000000001, 'open'), (12.71, 'close'), (12.85, 'open'), (12.95, 'close'), (13.1, 'open'), (13.17, 'close'), (13.24, 'open'), (13.31, 'close'), (13.5, 'open'), (13.6, 'close')]
    insult_1_wav_schedule= [(0.135, 'open'), (0.22, 'close'), (0.305, 'open'), (0.39, 'close'), (0.52, 'open'), (0.62, 'close'), (0.77, 'open'), (0.87, 'close'), (1.065, 'open'), (1.15, 'close'), (1.2349999999999999, 'open'), (1.32, 'close'), (1.5399999999999998, 'open'), (1.64, 'close'), (1.9699999999999998, 'open'), (2.07, 'close'), (2.27, 'open'), (2.37, 'close'), (2.51, 'open'), (2.61, 'close'), (2.85, 'open'), (2.95, 'close'), (3.09, 'open'), (3.19, 'close'), (3.35, 'open'), (3.45, 'close'), (3.665, 'open'), (3.74, 'close'), (3.83, 'open'), (3.89, 'close'), (3.95, 'open'), (4.01, 'close'), (4.180000000000001, 'open'), (4.28, 'close'), (4.585, 'open'), (4.67, 'close'), (4.779999999999999, 'open'), (4.84, 'close'), (4.9, 'open'), (4.96, 'close'), (5.029999999999999, 'open'), (5.1, 'close'), (5.78, 'open'), (5.88, 'close'), (5.98, 'open'), (6.08, 'close'), (6.23, 'open'), (6.33, 'close'), (6.44, 'open'), (6.54, 'close'), (6.640000000000001, 'open'), (6.74, 'close'), (6.92, 'open'), (7.02, 'close'), (7.19, 'open'), (7.29, 'close'), (7.5, 'open'), (7.6, 'close'), (7.78, 'open'), (7.88, 'close'), (8.1, 'open'), (8.2, 'close'), (9.88, 'open'), (9.98, 'close'), (11.47, 'open'), (11.57, 'close'), (13.06, 'open'), (13.16, 'close'), (14.59, 'open'), (14.69, 'close'), (14.91, 'open'), (15.01, 'close'), (15.345, 'open'), (15.41, 'close'), (15.475, 'open'), (15.54, 'close'), (15.68, 'open'), (15.78, 'close'), (15.92, 'open'), (16.02, 'close'), (16.169999999999998, 'open'), (16.24, 'close'), (16.31, 'open'), (16.38, 'close'), (16.57, 'open'), (16.67, 'close')]
    insult_2_wav_schedule= [(0.12000000000000001, 'open'), (0.22, 'close'), (0.32, 'open'), (0.42, 'close'), (0.615, 'open'), (0.71, 'close'), (0.8049999999999999, 'open'), (0.9, 'close'), (1.02, 'open'), (1.12, 'close'), (1.2650000000000001, 'open'), (1.36, 'close'), (1.455, 'open'), (1.55, 'close'), (1.8299999999999998, 'open'), (1.93, 'close'), (2.07, 'open'), (2.17, 'close'), (2.34, 'open'), (2.44, 'close'), (2.63, 'open'), (2.73, 'close'), (2.92, 'open'), (3.02, 'close'), (3.12, 'open'), (3.22, 'close'), (3.37, 'open'), (3.47, 'close'), (3.59, 'open'), (3.69, 'close'), (3.82, 'open'), (3.92, 'close'), (4.125, 'open'), (4.22, 'close'), (4.3149999999999995, 'open'), (4.41, 'close'), (4.67, 'open'), (4.77, 'close'), (5.08, 'open'), (5.18, 'close'), (5.390000000000001, 'open'), (5.49, 'close'), (5.640000000000001, 'open'), (5.74, 'close'), (6.010000000000001, 'open'), (6.11, 'close'), (7.78, 'open'), (7.88, 'close'), (9.38, 'open'), (9.48, 'close'), (10.96, 'open'), (11.06, 'close'), (12.49, 'open'), (12.59, 'close'), (12.81, 'open'), (12.91, 'close'), (13.245000000000001, 'open'), (13.31, 'close'), (13.375, 'open'), (13.44, 'close'), (13.58, 'open'), (13.68, 'close'), (13.82, 'open'), (13.92, 'close'), (14.07, 'open'), (14.14, 'close'), (14.21, 'open'), (14.28, 'close'), (14.46, 'open'), (14.56, 'close')]
    final_statement_wav_schedule= [(0.12, 'open'), (0.22, 'close'), (1.63, 'open'), (1.72, 'close'), (1.815, 'open'), (1.9, 'close'), (1.9849999999999999, 'open'), (2.07, 'close'), (2.1799999999999997, 'open'), (2.28, 'close'), (2.51, 'open'), (2.61, 'close'), (4.049999999999999, 'open'), (4.14, 'close'), (4.23, 'open'), (4.32, 'close'), (4.5, 'open'), (4.6, 'close'), (4.795, 'open'), (4.88, 'close'), (4.965, 'open'), (5.05, 'close'), (5.194999999999999, 'open'), (5.27, 'close'), (5.35, 'open'), (5.42, 'close'), (5.49, 'open'), (5.56, 'close'), (5.83, 'open'), (5.93, 'close'), (7.340000000000001, 'open'), (7.44, 'close'), (7.799999999999999, 'open'), (7.89, 'close'), (7.98, 'open'), (8.07, 'close'), (8.22, 'open'), (8.32, 'close'), (8.56, 'open'), (8.66, 'close')]
    output = True
    while output == True:
        say_insult(insult_0_wav_schedule, "insult_0.wav")
        time.sleep(2.0)
        say_insult(insult_1_wav_schedule, "insult_1.wav")
        time.sleep(2.0)
        say_insult(insult_2_wav_schedule, "insult_2.wav")
        time.sleep(2.0)
        say_insult(final_statement_wav_schedule, "final_statement.wav")
        time.sleep(2.0)

"""
Face Notes:
    Max Angles: 125°-165° (although only 30° is achieveable, since servo doesn't have enough torque to hold mouth at 25°)
Servo Specifications:
    Name: SG90
    Rotational Range:  180°
    Pulse Cycle: ca. 20 ms     
    Pulse Width:  500-2400 µs
"""

"""Raspberry Pi Recovery:
1) Use Raspberry Pi Flasher in order to wipe the SD card and then put Raspberry Pi OS onto the card.
2) Set up the SSH key
3) Use FileZilla in order to import all of the files from Windows to the Pi
"""

"""Raspberry Pi Startup:
1) ping raspberrypi -n 1 (checks availability of pi)
2) ssh insultinel26@raspberrypi
3) Raspberry Pi Connect
"""

"""Running the program:
1) Startup the Raspberry pi (see above)
2) Connect the WONDERBOOM 4 Speaker.
    a) Confirm that it is successfully going to play audio with: pw-play /path/to/insult_0.wav
3) python say_insult.py (from the correct directory of course, "Desktop/Insultinel_Files")
"""


