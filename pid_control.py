import tkinter as tk
from tkinter import ttk
import serial
import math

# Initialize serial communication
ser = serial.Serial("/dev/ttyACM0", 115200)  # Replace with your serial port

# Default PID values for PID1
DEFAULT_KP = 0.0
DEFAULT_KI = 0.0
DEFAULT_KD = 0.0

# Default PID values for PID2 (Position Control)
DEFAULT_KP2 = 0.0
DEFAULT_KI2 = 0.0
DEFAULT_KD2 = 0.0
# Default PID values for PID3 (Direction Control)
DEFAULT_KP3 = 0.0
DEFAULT_KI3 = 0.0
DEFAULT_KD3 = 0.0

# Default PID values for PID4 (Velocity Control)
DEFAULT_KP4 = 0.0
DEFAULT_KI4 = 0.0
DEFAULT_KD4 = 0.0

# Default max velocity (rad/s)
DEFAULT_MAX_VELOCITY = 0.3

# Current PID values from main.cpp
current_kP = DEFAULT_KP
current_kI = DEFAULT_KI
current_kD = DEFAULT_KD
current_kP2 = DEFAULT_KP2
current_kI2 = DEFAULT_KI2
current_kD2 = DEFAULT_KD2
current_kP3 = DEFAULT_KP3
current_kI3 = DEFAULT_KI3
current_kD3 = DEFAULT_KD3
current_kP4 = DEFAULT_KP4
current_kI4 = DEFAULT_KI4
current_kD4 = DEFAULT_KD4
current_max_velocity = DEFAULT_MAX_VELOCITY

# Current targetLegCommand value
current_target_leg_command = 50.0  # Default value


# Function to send updated PID values over serial
def send_pid_values():
    kP = kP_slider.get()
    kI = kI_slider.get()
    kD = kD_slider.get()
    kP2 = kP2_slider.get()
    kI2 = kI2_slider.get()
    kD2 = kD2_slider.get()
    kP3 = kP3_slider.get()
    kI3 = kI3_slider.get()
    kD3 = kD3_slider.get()
    kP4 = kP4_slider.get()
    kI4 = kI4_slider.get()
    kD4 = kD4_slider.get()
    max_velocity = max_velocity_slider.get()

    ser.write(f"P{kP:.8f}\n".encode())
    ser.write(f"I{kI:.8f}\n".encode())
    ser.write(f"D{kD:.8f}\n".encode())
    ser.write(f"Q{kP2:.8f}\n".encode())
    ser.write(f"W{kI2:.8f}\n".encode())
    ser.write(f"R{kD2:.8f}\n".encode())
    ser.write(f"A{kP3:.8f}\n".encode())
    ser.write(f"B{kI3:.8f}\n".encode())
    ser.write(f"C{kD3:.8f}\n".encode())
    ser.write(f"T{kP4:.8f}\n".encode())
    ser.write(f"U{kI4:.8f}\n".encode())
    ser.write(f"O{kD4:.8f}\n".encode())


# BLDC control commands
def bldc_start():
    ser.write(b"M\n")  # enable BLDC output


def bldc_stop():
    ser.write(b"N\n")  # disable BLDC output


def bldc_toggle():
    ser.write(b"T\n")  # toggle BLDC enable


# Servo X-axis balancing commands
def servo_balance_x_enable():
    try:
        ser.write(b"E\n")
    except Exception as e:
        print("Serial send error (enable X-balance):", e)


def servo_balance_x_disable():
    try:
        ser.write(b"e\n")
    except Exception as e:
        print("Serial send error (disable X-balance):", e)


# Function to send updated targetLegCommand over serial
def send_target_leg_command():
    target_leg_command = target_leg_command_slider.get()
    ser.write(f"V{target_leg_command:.8f}\n".encode())


# Function to send max velocity
def send_max_velocity():
    max_vel = max_velocity_slider.get()
    ser.write(f"M{max_vel:.8f}\n".encode())


# Function to send movement commands
def send_movement_command(command):
    ser.write(f"{command}\n".encode())


# Functions to send servo angles
def send_both_servo_angles():
    angle1 = servo1_slider.get()
    angle2 = servo2_slider.get()
    # Send both in quick succession to apply atomically on device side
    ser.write(f"X{angle1:.2f}\n".encode())
    ser.write(f"Y{angle2:.2f}\n".encode())


def send_servo1_angle():
    # For backward-compatibility: setting one also sets both
    send_both_servo_angles()


def send_servo2_angle():
    # For backward-compatibility: setting one also sets both
    send_both_servo_angles()


# Function to toggle logging
def toggle_logging():
    ser.write("G\n".encode())
    print("Toggle logging command sent")


# Function to update value labels
def update_label(slider, label):
    label.config(text=f"{slider.get():.8f}")


# Create the GUI
root = tk.Tk()
root.title("PID Control")
root.geometry("800x800")  # Increase window size to accommodate buttons

# PID1 sliders
ttk.Label(root, text="PID1 - kP").pack()
kP_frame = ttk.Frame(root)
kP_frame.pack(fill="x", padx=20)  # Add padding and make the frame fill horizontally
kP_label = ttk.Label(kP_frame, text=f"{current_kP:.8f}")  # Define label before slider
kP_label.pack(side="left")
kP_slider = ttk.Scale(
    kP_frame,
    from_=0,
    to=current_kP + 0.18,
    orient="horizontal",
    command=lambda v: update_label(kP_slider, kP_label),
)
kP_slider.set(current_kP)
kP_slider.pack(
    side="left", fill="x", expand=True
)  # Make the slider fill the remaining space

ttk.Label(root, text="PID1 - kI").pack()
kI_frame = ttk.Frame(root)
kI_frame.pack(fill="x", padx=20)
kI_label = ttk.Label(kI_frame, text=f"{current_kI:.8f}")  # Define label before slider
kI_label.pack(side="left")
kI_slider = ttk.Scale(
    kI_frame,
    from_=0,
    to=0.005,
    orient="horizontal",
    command=lambda v: update_label(kI_slider, kI_label),
)
kI_slider.set(current_kI)
kI_slider.pack(side="left", fill="x", expand=True)

ttk.Label(root, text="PID1 - kD").pack()
kD_frame = ttk.Frame(root)
kD_frame.pack(fill="x", padx=20)
kD_label = ttk.Label(kD_frame, text=f"{current_kD:.8f}")  # Define label before slider
kD_label.pack(side="left")
kD_slider = ttk.Scale(
    kD_frame,
    from_=0,
    to=current_kD + 0.004,
    orient="horizontal",
    command=lambda v: update_label(kD_slider, kD_label),
)
kD_slider.set(current_kD)
kD_slider.pack(side="left", fill="x", expand=True)

# PID2 sliders (Position Control)
ttk.Label(root, text="PID2 - Position Control - kP").pack()
kP2_frame = ttk.Frame(root)
kP2_frame.pack(fill="x", padx=20)
kP2_label = ttk.Label(
    kP2_frame, text=f"{current_kP2:.8f}"
)  # Define label before slider
kP2_label.pack(side="left")
kP2_slider = ttk.Scale(
    kP2_frame,
    from_=-10,
    to=10,
    orient="horizontal",
    command=lambda v: update_label(kP2_slider, kP2_label),
)
kP2_slider.set(current_kP2)
kP2_slider.pack(side="left", fill="x", expand=True)

ttk.Label(root, text="PID2 - Position Control - kI").pack()
kI2_frame = ttk.Frame(root)
kI2_frame.pack(fill="x", padx=20)
kI2_label = ttk.Label(
    kI2_frame, text=f"{current_kI2:.8f}"
)  # Define label before slider
kI2_label.pack(side="left")
kI2_slider = ttk.Scale(
    kI2_frame,
    from_=-20,
    to=current_kI2 + 20,
    orient="horizontal",
    command=lambda v: update_label(kI2_slider, kI2_label),
)
kI2_slider.set(current_kI2)
kI2_slider.pack(side="left", fill="x", expand=True)

ttk.Label(root, text="PID2 - Position Control - kD").pack()
kD2_frame = ttk.Frame(root)
kD2_frame.pack(fill="x", padx=20)
kD2_label = ttk.Label(
    kD2_frame, text=f"{current_kD2:.8f}"
)  # Define label before slider
kD2_label.pack(side="left")
kD2_slider = ttk.Scale(
    kD2_frame,
    from_=-2.5,
    to=2.5,
    orient="horizontal",
    command=lambda v: update_label(kD2_slider, kD2_label),
)
kD2_slider.set(current_kD2)
kD2_slider.pack(side="left", fill="x", expand=True)

# Servo X-Balance PID sliders (mapped to A/B/C)
ttk.Label(root, text="Servo X-Balance PID - kP").pack()
kP3_frame = ttk.Frame(root)
kP3_frame.pack(fill="x", padx=20)
kP3_label = ttk.Label(kP3_frame, text=f"{current_kP3:.8f}")
kP3_label.pack(side="left")
kP3_slider = ttk.Scale(
    kP3_frame,
    from_=-3,
    to=3,
    orient="horizontal",
    command=lambda v: update_label(kP3_slider, kP3_label),
)
kP3_slider.set(current_kP3)
kP3_slider.pack(side="left", fill="x", expand=True)

ttk.Label(root, text="Servo X-Balance PID - kI").pack()
kI3_frame = ttk.Frame(root)
kI3_frame.pack(fill="x", padx=20)
kI3_label = ttk.Label(kI3_frame, text=f"{current_kI3:.8f}")
kI3_label.pack(side="left")
kI3_slider = ttk.Scale(
    kI3_frame,
    from_=0,
    to=current_kI3 + 0.5,
    orient="horizontal",
    command=lambda v: update_label(kI3_slider, kI3_label),
)
kI3_slider.set(current_kI3)
kI3_slider.pack(side="left", fill="x", expand=True)

ttk.Label(root, text="Servo X-Balance PID - kD").pack()
kD3_frame = ttk.Frame(root)
kD3_frame.pack(fill="x", padx=20)
kD3_label = ttk.Label(kD3_frame, text=f"{current_kD3:.8f}")
kD3_label.pack(side="left")
kD3_slider = ttk.Scale(
    kD3_frame,
    from_=0,
    to=1,
    orient="horizontal",
    command=lambda v: update_label(kD3_slider, kD3_label),
)
kD3_slider.set(current_kD3)
kD3_slider.pack(side="left", fill="x", expand=True)

# PID4 sliders (Velocity Control)
ttk.Label(root, text="PID4 - Velocity Control - kP").pack()
kP4_frame = ttk.Frame(root)
kP4_frame.pack(fill="x", padx=20)
kP4_label = ttk.Label(kP4_frame, text=f"{current_kP4:.8f}")
kP4_label.pack(side="left")
kP4_slider = ttk.Scale(
    kP4_frame,
    from_=-5,
    to=5,
    orient="horizontal",
    command=lambda v: update_label(kP4_slider, kP4_label),
)
kP4_slider.set(current_kP4)
kP4_slider.pack(side="left", fill="x", expand=True)

ttk.Label(root, text="PID4 - Velocity Control - kI").pack()
kI4_frame = ttk.Frame(root)
kI4_frame.pack(fill="x", padx=20)
kI4_label = ttk.Label(kI4_frame, text=f"{current_kI4:.8f}")
kI4_label.pack(side="left")
kI4_slider = ttk.Scale(
    kI4_frame,
    from_=-5,
    to=5,
    orient="horizontal",
    command=lambda v: update_label(kI4_slider, kI4_label),
)
kI4_slider.set(current_kI4)
kI4_slider.pack(side="left", fill="x", expand=True)

ttk.Label(root, text="PID4 - Velocity Control - kD").pack()
kD4_frame = ttk.Frame(root)
kD4_frame.pack(fill="x", padx=20)
kD4_label = ttk.Label(kD4_frame, text=f"{current_kD4:.8f}")
kD4_label.pack(side="left")
kD4_slider = ttk.Scale(
    kD4_frame,
    from_=-5,
    to=5,
    orient="horizontal",
    command=lambda v: update_label(kD4_slider, kD4_label),
)
kD4_slider.set(current_kD4)
kD4_slider.pack(side="left", fill="x", expand=True)

# Max Velocity slider
ttk.Label(root, text="Max Velocity (rad/s)").pack()
max_velocity_frame = ttk.Frame(root)
max_velocity_frame.pack(fill="x", padx=20)
max_velocity_label = ttk.Label(max_velocity_frame, text=f"{current_max_velocity:.8f}")
max_velocity_label.pack(side="left")
max_velocity_slider = ttk.Scale(
    max_velocity_frame,
    from_=0,
    to=6.0,
    orient="horizontal",
    command=lambda v: (update_label(max_velocity_slider, max_velocity_label), send_max_velocity()),
)
max_velocity_slider.set(current_max_velocity)
max_velocity_slider.pack(side="left", fill="x", expand=True)

# Slider for targetLegCommand
ttk.Label(root, text="Target Leg Command").pack()
target_leg_command_frame = ttk.Frame(root)
target_leg_command_frame.pack(fill="x", padx=20)
target_leg_command_label = ttk.Label(
    target_leg_command_frame, text=f"{current_target_leg_command:.8f}"
)
target_leg_command_label.pack(side="left")
target_leg_command_slider = ttk.Scale(
    target_leg_command_frame,
    from_=0,
    to=100,
    orient="horizontal",
    command=lambda v: update_label(target_leg_command_slider, target_leg_command_label),
)
target_leg_command_slider.set(current_target_leg_command)
target_leg_command_slider.pack(side="left", fill="x", expand=True)

# Movement & control buttons
movement_frame = ttk.Frame(root)
movement_frame.pack(pady=20)

forward_button = ttk.Button(
    movement_frame, text="Forward", command=lambda: send_movement_command("f")
)
forward_button.pack(side="left", padx=10)

backward_button = ttk.Button(
    movement_frame, text="Backward", command=lambda: send_movement_command("b")
)
backward_button.pack(side="left", padx=10)

stop_move_button = ttk.Button(
    movement_frame, text="Stop Move", command=lambda: send_movement_command("S")
)
stop_move_button.pack(side="left", padx=10)

toggle_log_button = ttk.Button(
    movement_frame, text="Toggle Log", command=toggle_logging
)
toggle_log_button.pack(side="left", padx=10)

# BLDC enable/disable buttons
bldc_frame = ttk.Frame(root)
bldc_frame.pack(pady=10)
bldc_start_button = ttk.Button(bldc_frame, text="BLDC Start", command=bldc_start)
bldc_start_button.pack(side="left", padx=10)
bldc_stop_button = ttk.Button(bldc_frame, text="BLDC Stop", command=bldc_stop)
bldc_stop_button.pack(side="left", padx=10)
bldc_toggle_button = ttk.Button(bldc_frame, text="BLDC Toggle", command=bldc_toggle)
bldc_toggle_button.pack(side="left", padx=10)

# Servo X-axis balancing controls
servo_balance_frame = ttk.Frame(root)
servo_balance_frame.pack(pady=10)
servo_balance_on_button = ttk.Button(
    servo_balance_frame, text="Servo X-Balance ON", command=servo_balance_x_enable
)
servo_balance_on_button.pack(side="left", padx=10)
servo_balance_off_button = ttk.Button(
    servo_balance_frame, text="Servo X-Balance OFF", command=servo_balance_x_disable
)
servo_balance_off_button.pack(side="left", padx=10)

# Update button
update_button = ttk.Button(root, text="Update PID Values", command=send_pid_values)
update_button.pack(pady=10)

# (FOC PID controls removed to avoid command collisions with BLDC controls)

# Update button for targetLegCommand
update_target_leg_command_button = ttk.Button(
    root, text="Update Target Leg Command", command=send_target_leg_command
)
update_target_leg_command_button.pack(pady=10)

# Servo controls
ttk.Label(root, text="Servo 1 Angle (GPIO 11)").pack()
servo1_frame = ttk.Frame(root)
servo1_frame.pack(fill="x", padx=20)
servo1_value = ttk.Label(servo1_frame, text="0.00")
servo1_value.pack(side="left")
servo1_slider = ttk.Scale(
    servo1_frame,
    from_=103 + 15,
    to=103 - 10,
    orient="horizontal",
    command=lambda v: servo1_value.config(text=f"{servo1_slider.get():.2f}"),
)
servo1_slider.set(0)
servo1_slider.pack(side="left", fill="x", expand=True)

ttk.Label(root, text="Servo 2 Angle (GPIO 4)").pack()
servo2_frame = ttk.Frame(root)
servo2_frame.pack(fill="x", padx=20)
servo2_value = ttk.Label(servo2_frame, text="0.00")
servo2_value.pack(side="left")
servo2_slider = ttk.Scale(
    servo2_frame,
    from_=85 - 15,
    to=85 + 10,
    orient="horizontal",
    command=lambda v: servo2_value.config(text=f"{servo2_slider.get():.2f}"),
)
servo2_slider.set(0)
servo2_slider.pack(side="left", fill="x", expand=True)
servo2_btn = ttk.Button(root, text="Set", command=send_both_servo_angles)
servo2_btn.pack(side="left", padx=10)

# =====================
# Control Pad (XY) for realtime servo control
# Y -> average of two servos; X -> difference between two servos
# =====================

# Servo baseline and limits (degrees)
SERVO0_CENTER = 103.0
SERVO1_CENTER = 85.0
SERVO0_MIN, SERVO0_MAX = 93.0, 118.0
SERVO1_MIN, SERVO1_MAX = 70.0, 95.0

# Control pad spans (how much to move with full deflection)
# Average adds equally to both; Difference splits +/- equally
PAD_AVG_SPAN = 10.0  # deg at |Y|=1 (each servo +10/-10)
PAD_DIFF_SPAN = 20.0  # deg at |X|=1 (servo0 +10, servo1 -10)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


control_pad_frame = ttk.LabelFrame(
    root, text="Control Pad (press & hold): X=difference, Y=average"
)
control_pad_frame.pack(fill="x", padx=20, pady=10)

PAD_SIZE = 300
pad = tk.Canvas(
    control_pad_frame,
    width=PAD_SIZE,
    height=PAD_SIZE,
    bg="#20252b",
    highlightthickness=1,
    highlightbackground="#555",
)
pad.pack()

# Draw axes
pad.create_rectangle(1, 1, PAD_SIZE - 1, PAD_SIZE - 1, outline="#777")
pad.create_line(PAD_SIZE / 2, 0, PAD_SIZE / 2, PAD_SIZE, fill="#444")
pad.create_line(0, PAD_SIZE / 2, PAD_SIZE, PAD_SIZE / 2, fill="#444")

# Cursor indicator
cursor_radius = 6
cursor = pad.create_oval(
    PAD_SIZE / 2 - cursor_radius,
    PAD_SIZE / 2 - cursor_radius,
    PAD_SIZE / 2 + cursor_radius,
    PAD_SIZE / 2 + cursor_radius,
    outline="#00d1b2",
    fill="",
)

_pad_pressed = False
_send_job = None
_last_norm = (0.0, 0.0)


def _update_cursor(x, y):
    r = cursor_radius
    pad.coords(cursor, x - r, y - r, x + r, y + r)


def _canvas_to_norm(x, y):
    # Normalize to [-1,1], with center (0,0), y positive up
    nx = (x - PAD_SIZE / 2) / (PAD_SIZE / 2)
    ny = (PAD_SIZE / 2 - y) / (PAD_SIZE / 2)
    return (clamp(nx, -1.0, 1.0), clamp(ny, -1.0, 1.0))


def _norm_to_angles(nx, ny):
    # Map normalized X/Y to servo angles
    avg = ny * PAD_AVG_SPAN
    diff = nx * PAD_DIFF_SPAN
    a0 = SERVO0_CENTER + avg + diff / 2.0
    a1 = SERVO1_CENTER + avg - diff / 2.0
    # Clamp to physical limits
    a0 = clamp(a0, SERVO0_MIN, SERVO0_MAX)
    a1 = clamp(a1, SERVO1_MIN, SERVO1_MAX)
    return a0, a1


def _send_angles_periodic():
    global _send_job
    if _pad_pressed:
        nx, ny = _last_norm
        a0, a1 = _norm_to_angles(nx, ny)
        try:
            ser.write(f"Z{a0:.2f} {a1:.2f}\n".encode())
        except Exception as e:
            print("Serial send error:", e)
        # Update sliders for visual feedback
        try:
            servo1_slider.set(a0)
            servo1_value.config(text=f"{a0:.2f}")
            servo2_slider.set(a1)
            servo2_value.config(text=f"{a1:.2f}")

            send_both_servo_angles()
        except Exception:
            pass
        _send_job = root.after(40, _send_angles_periodic)  # ~25 Hz
    else:
        _send_job = None


def _on_pad_press(event):
    global _pad_pressed, _last_norm
    _pad_pressed = True
    x = clamp(event.x, 0, PAD_SIZE)
    y = clamp(event.y, 0, PAD_SIZE)
    _update_cursor(x, y)
    _last_norm = _canvas_to_norm(x, y)
    if _send_job is None:
        _send_angles_periodic()


def _on_pad_move(event):
    if not _pad_pressed:
        return
    x = clamp(event.x, 0, PAD_SIZE)
    y = clamp(event.y, 0, PAD_SIZE)
    _update_cursor(x, y)
    # Update normalized target (send loop will transmit)
    global _last_norm
    _last_norm = _canvas_to_norm(x, y)


def _on_pad_release(event):
    global _pad_pressed
    _pad_pressed = False


pad.bind("<ButtonPress-1>", _on_pad_press)
pad.bind("<B1-Motion>", _on_pad_move)
pad.bind("<ButtonRelease-1>", _on_pad_release)

root.mainloop()
