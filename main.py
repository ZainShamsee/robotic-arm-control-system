import tkinter as tk
from tkinter import ttk
import math
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import hashlib
import sqlite3
import serial
import time

# colour scheme:
BG_MAIN  = "#0f1115"
BG_PANEL = "#0a0a0a"
FG_TEXT  = "#e6e6eb"
FG_MUTED = "#9aa0a6"
ACCENT   = "#ff5e0d"

# tkinter setup:
root = tk.Tk()
root.title("Helio Studio")
root.geometry("1200x700")
root.configure(bg=BG_MAIN)
root.attributes('-alpha', 0.95)
root.resizable(False, False)

app = tk.Frame(root, bg=BG_PANEL)
app.pack(fill="both", expand=True)

# global variables
last_thetas = [0,0,0,0]
last_ik_thetas = [0,0,0,0]
current_user = None
robot_connected = False
sendable = False
sendable_fk = False

# Devanit-Hartenberg parameters. Intrinsic to any robotic arm - a set of values describing the rotation of each
# joint from the main plane of the arm and the length of each joint in each direction.
dhs = [
    {'alpha': math.pi/2, 'r': 0.0,  'd': 9.4},
    {'alpha': 0.0,       'r': 10.4 , 'd': 0.0},
    {'alpha': 0.0,       'r': 12.5, 'd': 0.0},
    {'alpha': 0.0,       'r': 18.2,  'd': 0.0},
]


# functions:
def show_frame(frame):
    # lifts a frame for whenever a page is opened

    # parameters:
    #   frame - the frame to be lifted.

    frame.lift()


def login():
    # allows the user to log in to the program. Connects to the helio database and validates login credentials and
    # updates the global variable current_user to the user_id of the current user.

    global current_user

    conn = sqlite3.connect("helio.db")
    cursor = conn.cursor()

    # SQL query to return the user_id from the users table where the username and password matches the entered one.
    cursor.execute(
        "SELECT user_id FROM users WHERE username=? AND password_hash=?",
        (username.get(), hash_password(password.get()))
    )

    result = cursor.fetchone()
    conn.close()

    if result: # checks whether a value was returned. If so it sets the current user to their respective user_id,
        current_user = result[0]    # before opening the menu. If not, it returns that the username or password is
        show_frame(menu_frame)      # invalid.
    else:
        wrongLogin.config(text="Invalid username or password", fg="red")


def create_func():
    # allows a user to create an account. Performs range check, length check, and checks whether the entered password
    # contains a number and a special character.

    global current_user

    username = username_cr.get()
    password = password_cr.get()
    if len(username) > 0: # presence check - checks there is a username
        if len(password) > 8: # range check - checks that the length of the password is greater than 8
            cr_result.config(text="Please enter a password 8 characters or longer...", fg="red")
        else:
            num_flag = False
            special_flag = False
            special_chars = ['[', '@', '_', '!', '#', '$', '%', '^', '&', '*', '(', ')', '<', '>', '?', '/', "'\'", "|",
                             "}", "{", '~', ":", "]"]
            for i in password: # loops through characters in the password and checks whether there is at least one
                try:           # integer and special character.
                    int(i)
                except ValueError:
                    if i in special_chars:
                        special_flag = True
                else:
                    num_flag = True
            if not num_flag: # checks if there is a number
                cr_result.config(text="Please enter a password containing a number...", fg="red")
            elif not special_flag: # checks if there is a special character
                cr_result.config(text="Please enter a password containing a special character", fg="red")
            else:
                current_user = create_user(username, password)
                show_frame(menu_frame)

    else:
        cr_result.config(text="Please fill in the fields...")


def open_fk():
    # opens the forwards kinematics frame and draws the baseline positions of the arm on the visualisation.
    # Additionally, inserts the latest theta and roll entries into the entry fields.

    show_frame(fk_frame)

    latest = get_latest_fk(current_user)

    if latest: # checks whether there is a latest record in the fk_sessions field
        for i in range(4):
            theta_entries[i].delete(0, "end")
            theta_entries[i].insert(0, str(latest[i]))

        roll_entry.delete(0, "end")
        roll_entry.insert(0, str(latest[4]))

        thetas = list(latest[:4])
        T, positions = forward_kinematics(dhs, thetas)
        draw_arm(positions, ax, canvas)
    else: # if no latest record, draws the arm in the baseline position
        draw_arm(baseline_positions, ax, canvas)


def hash_password(password):
    # hashes the password using SHA-256 hashing.

    return hashlib.sha256(password.encode()).hexdigest()


def create_user(username, password):
    # opens and inserts a new user into the helio.db database. This user will have already been validated by
    # create_func.

    # parameters:
    #   username - username to be inserted into the database
    #   password - password to be hashed and inserted into the database

    conn = sqlite3.connect("helio.db")
    cursor = conn.cursor()

    # SQL query to insert username and hashed password into the users table.
    cursor.execute(
        "INSERT INTO users(username, password_hash) VALUES (?, ?)",
        (username, hash_password(password))
    )

    new_user_id = cursor.lastrowid

    conn.commit()
    conn.close()

    return new_user_id


def dh_matrix(r, alpha, d, theta):
    # creates a homogeneous transformation matrix for a joint in the arm based on the joints dh-parameter. This matrix
    # will be multiplied by each other joint's matrix in the forwards kinematics calculation.

    # parameters:
    #   r - the dh-parameter representing the link length along the x-axis for the joint
    #   alpha - the dh-parameter representing the rotation about the common normal of the joint
    #   d - the dh-parameter representing the offset from the main x-axis along the previous z of the joint
    #   theta - the dh-parameter representing desired rotation around the x-axis of the joint

    ca = math.cos(alpha)
    ct = math.cos(theta)
    sa = math.sin(alpha)
    st = math.sin(theta)

    return [[ct, -st*ca, st*sa, r*ct],
            [st, ct*ca, -ct*sa, r*st],
            [0, sa, ca, d],
            [0, 0, 0, 1]]


def forward_kinematics(dhs, thetas):
    # calculates an overall transformation across all links by making a homogeneous transformation matrix for each
    # joint using the dh_matrix() function and multiplying each by each of the previous joint transformations.

    T = [[1, 0, 0, 0],  # identity matrix
         [0, 1, 0, 0],
         [0, 0, 1, 0],
         [0, 0, 0, 1]]
    positions = [[0, 0, 0]]

    for i in range(4): # loops through each joint
        alpha = dhs[i].get("alpha")
        r = dhs[i].get("r")
        d = dhs[i].get("d")
        theta = thetas[i]
        A = dh_matrix(r, alpha, d, theta)
        T = np.matmul(T, A)
        positions.append([T[0][3], T[1][3], T[2][3]]) # extracts the final position of the end effector and appends it
                                                      # to the positions list
    return T, positions


def run_fk():
    # runs the forwards kinematics algorithm when the calculate forwards kinematics button is pressed. First validates
    # that each of the angles in the entries are within the servo range of ±π/2 radians.

    global last_thetas, sendable_fk

    try:
        thetas = [float(entry.get()) for entry in theta_entries]
        last_thetas = thetas

        if degrees_flag.get(): # checks whether the degrees checkbox has been ticked.
            thetas = [(i * math.pi) / 180 for i in thetas]

        for i in thetas: # loops through the input theta values and checks whether any are out of the range of ±π/2 rad.
            if (i > (math.pi/2)) or (i < -(math.pi/2)):
                result_label.config(text="Input out of range", fg="red")
                if send_to_arm.cget("state") == "normal":
                    send_to_arm.config(state="disabled")
                break
        else:
            roll = float(roll_entry.get())

            T, positions = forward_kinematics(dhs, thetas) # calculates the final transformation matrix and final end
                                                           # effector position using the forwards_kinematics() function.
            position = positions[-1]
            result_label.config(
                text=f"Position:\nX: {position[0]:.3f}\nY: {position[1]:.3f}\nZ: {position[2]:.3f}",
                fg=ACCENT
            )

            draw_arm(positions, ax, canvas) # redraws the arm based on the new positions.

            sendable_fk = True
            if send_to_arm.cget("state") == "disabled": # checks whether the button is disabled and if so enables it.
                send_to_arm.config(state="normal")

            save_fk(current_user, thetas, roll, position) # saves values to database

    except ValueError:
        result_label.config(text="Invalid input", fg="red")


def save_fk(user_id, thetas, roll, position):
    # saves forwards kinematics inputs and outputs to the fk_sessions table of the database

    # parameters:
    #   user_id - the user that is saving values
    #   thetas - the input angles to be saved
    #   roll - the input roll to be saved
    #   position - the final outputted position to be saved

    conn = sqlite3.connect("helio.db")
    cursor = conn.cursor()

    # SQL query to insert user_id, theta values roll, and position into fk_sessions.
    cursor.execute("""
            INSERT INTO fk_sessions(
                user_id, theta1, theta2, theta3, theta4,
                roll, x, y, z
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
        """, (
        user_id,
        thetas[0], thetas[1], thetas[2], thetas[3],
        roll,
        position[0], position[1], position[2]
    ))

    conn.commit()
    conn.close()


def send_angles_to_arm(thetas):
    # sends the angles to the esp-32 via serial connection.

    # parameters:
    #   thetas - the angles to be sent via serial connection

    try: # attempts serial connection to esp-32, if not prints serial error
        if not degrees_flag.get(): # checks whether the degrees flag is checked. If so, sets deg_angles to thetas, and
            deg_angles = [math.degrees(t) for t in thetas]      # if not converts theta values to degrees.
        else:
            deg_angles = thetas

        # connects via pyserial to the esp32 through the correct port at a baud rate of 115200.
        ser = serial.Serial(
            port="/dev/cu.usbserial-110",
            baudrate=115200,
            timeout=1
        )

        time.sleep(2)
        message = f"{deg_angles[0]:.2f},{deg_angles[1]:.2f},{deg_angles[2]:.2f},{deg_angles[3]:.2f}\n"
        ser.write(message.encode())
        print("Sent:", message)
        ser.close()

    except Exception as e:
        print("Serial Error:", e)


def draw_arm(positions, ax, canvas):
    # creates the 3D visualisation of the arm.

    # parameters:
    #   positions - the position of each node to be drawn
    #   ax - the axes being drawn on
    #   canvas - the canvas being drawn on

    ax.clear()

    # extracts x, y and z coordinates of each joint from positions
    xs = [p[0] for p in positions]
    ys = [p[1] for p in positions]
    zs = [p[2] for p in positions]

    # sets up a canvas and plots x, y and z coordinates of each joint, connecting them with lines.
    ax.plot(xs, ys, zs, "-o",
            linewidth=3,
            markersize=7,
            markerfacecolor=ACCENT,
            markeredgecolor="white")

    # sets limits, labels and colours to each axis.
    ax.set_xlim(-20, 20)
    ax.set_ylim(-20, 20)
    ax.set_zlim(0, 40)

    ax.set_xlabel("X", color=FG_TEXT)
    ax.set_ylabel("Y", color=FG_TEXT)
    ax.set_zlabel("Z", color=FG_TEXT)
    ax.set_box_aspect([1, 1, 1])
    ax.grid(True, color=FG_MUTED, alpha=0.3)
    ax.tick_params(colors="white")
    ax.set_facecolor(BG_PANEL)

    ax.xaxis.pane.set_facecolor(BG_PANEL)
    ax.yaxis.pane.set_facecolor(BG_PANEL)
    ax.zaxis.pane.set_facecolor(BG_PANEL)

    ax.xaxis.pane.set_edgecolor(FG_MUTED)
    ax.yaxis.pane.set_edgecolor(FG_MUTED)
    ax.zaxis.pane.set_edgecolor(FG_MUTED)

    ax.xaxis._axinfo["grid"]["color"] = "#31374d"
    ax.yaxis._axinfo["grid"]["color"] = "#31374d"
    ax.zaxis._axinfo["grid"]["color"] = "#31374d"

    canvas.draw()


def open_ik():
    # opens the inverse kinematics frame, drawing the visualisation and inserting latest values of x, y, z and roll into
    # the entry fields.

    show_frame(ik_frame)

    latest = get_latest_ik(current_user)

    if latest: # checks whether there is a latest result in ik_sessions for selected user_id
        labels = ["X", "Y", "Z", "Roll"]

        for i, label in enumerate(labels):
            ik_entries[label].delete(0, "end")
            ik_entries[label].insert(0, str(latest[i]))

        try: # attempts to draw arm using inverse_kinematics function and then using forwards_kinematics to find the
            thetas = inverse_kinematics(    # positions of each node.
                latest[0], latest[1], latest[2], latest[3], dhs
            )

            T, positions = forward_kinematics(dhs, thetas[:4])
            draw_arm(positions, ax_ik, canvas_ik)
        except ValueError:
            draw_arm(baseline_positions, ax_ik, canvas_ik)

    else:
        draw_arm(baseline_positions, ax_ik, canvas_ik)


def inverse_kinematics(x, y, z, roll, dhs):
    # uses algebra to find the required coordinates to reach a desired x, y, and z position.

    # parameters:
    #   x, y, z - the input coordinates
    #   roll - the input roll
    #   dhs - the dh-parameters intrinsic to the arm

    d1 = dhs[0]["d"]
    L1 = dhs[1]["r"]
    L2 = dhs[2]["r"]
    L3 = dhs[3]["r"]

    # calculates theta 1 by finding the arctan of y/x
    theta1 = math.atan2(y, x)

    r = math.sqrt(x**2 + y**2)
    z_offset = z - d1

    L23 = L2 + L3
    D = math.sqrt(r**2 + z_offset**2)

    if D > (L1 + L23): # checks whether the distance to the coordinates are greater than the length of the arm. If so
        raise ValueError("Target position unreachable") # stops the calculation and warns the user.

    cos_theta3 = (D**2 - L1**2 - L23**2) / (2 * L1 * L23)
    theta3 = math.acos(cos_theta3) # calculates theta 3 using the cosine rule.

    phi = math.atan2(z_offset, r)
    psi = math.atan2(L23 * math.sin(theta3),
    L1 + L23 * math.cos(theta3))
    theta2 = phi - psi # calculates theta 2 by subtracting the helper angles.

    theta4 = 0.0 # sets theta 4 to 0.

    return theta1, theta2, theta3, theta4, roll


def run_ik():
    # runs the inverse kinematics function when the user clicks the 'calculate inverse kinematics' button and checks
    # whether the output angles are in the appropriate range to send to the arm

    global last_ik_thetas, sendable

    try: # attempts to calculate forward kinematics from inputted coordinates
        x = float(ik_entries["X"].get())
        y = float(ik_entries["Y"].get())
        z = float(ik_entries["Z"].get())
        roll = float(ik_entries["Roll"].get())

        thetas = inverse_kinematics(x, y, z, roll, dhs)

        T, positions = forward_kinematics(dhs, thetas[:4]) # reverses the calculation to find the position of each node
        draw_arm(positions, ax_ik, canvas_ik)              # so that it can be drawn.

        save_ik(current_user, [x, y, z, roll], thetas) # saves values to the database

        ik_result.config(
            text=(
                f"θ1: {thetas[0]:.3f}\n"
                f"θ2: {thetas[1]:.3f}\n"
                f"θ3: {thetas[2]:.3f}\n"
                f"θ4: {thetas[3]:.3f}"
            ),
            fg=ACCENT
        )

        last_ik_thetas = thetas[:4]

        sendable = True
        for i in last_ik_thetas: # checks whether the values are in the range of ±π/2 radians
            if (i > (math.pi/2)) or i < (-math.pi/2):
                sendable = False

        if not robot_connected: # checks whether the robot is connected
            sendable = False

        if sendable: # checks whether the previous tests have been passed.
            if send_to_arm_ik.cget("state") == "disabled": # sets the button to enabled if passed.
                send_to_arm_ik.config(state="normal")
            sendable_result.config(fg=ACCENT, text="Result within servo range")
        else:
            if send_to_arm_ik.cget("state") == "normal": # disables the button if not passed.
                send_to_arm_ik.config(state="disabled")
            sendable_result.config(fg="red", text="Result outside of servo range...")

    except ValueError as error:
        ik_result.config(text=str(error), fg="red")
        if send_to_arm_ik.cget("state") == "normal":
            send_to_arm_ik.config(state="disabled")
        sendable_result.config(fg="red", text="Result outside of servo range...")


def save_ik(user_id, target, thetas):
    # saves inverse kinematics input, results and current user to the ik_sessions table.

    # parameters:
    #   user_id - user corresponding to value being saved.
    #   target - the target coordinates to be saved.
    #   thetas - the output angles to be saved

    conn = sqlite3.connect("helio.db")
    cursor = conn.cursor()

    # SQL query to insert user_id, target coordinates and roll, and output angles into the database.
    cursor.execute(""" 
        INSERT INTO ik_sessions(
            user_id,
            target_x, target_y, target_z, target_roll,
            theta1, theta2, theta3, theta4
        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
    """, (
        user_id,
        target[0], target[1], target[2], target[3],
        thetas[0], thetas[1], thetas[2], thetas[3]
    ))

    conn.commit()
    conn.close()


def get_latest_fk(user_id):
    # retrieves the latest forwards kinematics data from the database

    # parameters:
    #   user_id - the current logged-in user who is retrieving data.

    conn = sqlite3.connect("helio.db")
    cursor = conn.cursor()

    # SQL query to retrieve all theta values and roll from the fk_sessions table, where the user_id is the current user.
    cursor.execute("""
        SELECT theta1, theta2, theta3, theta4, roll
        FROM fk_sessions
        WHERE user_id=?
        ORDER BY created_at DESC
        LIMIT 1
    """, (user_id,))

    result = cursor.fetchone()
    conn.close()
    return result


def get_latest_ik(user_id):
    # retrieves the latest inverse kinematics data from the database

    # parameters:
    #   user_id - the current logged-in user who is retrieving data.

    conn = sqlite3.connect("helio.db")
    cursor = conn.cursor()

    # SQL query to retrieve all target coordinates and roll from the fk_sessions table, where the user_id is the current user.
    cursor.execute("""
        SELECT target_x, target_y, target_z, target_roll
        FROM ik_sessions
        WHERE user_id=?
        ORDER BY created_at DESC
        LIMIT 1
    """, (user_id,))

    result = cursor.fetchone()
    conn.close()
    return result


def change_angle_info():
    # checks whether the degrees flag is checked.

    if degrees_flag.get(): # runs the degrees_enabled() function if checked, if not runs the degrees_disabled() function.
        degrees_enabled()
    else:
        degrees_disabled()


def degrees_enabled():
    # configures the angle info label to show degrees values

    info_label.config(text="Angle range: -90 < θ < 90")


def degrees_disabled():
    # configures the angle info label to show radian values

    info_label.config(text="Angle range: -π/2 < θ < π/2")


def check_robot_connection():
    # checks whether the robot is connected to the serial connection

    global robot_connected

    try: # attempts serial connection.
        ser = serial.Serial(
            port="/dev/cu.usbserial-110",
            baudrate=115200,
            timeout=0.5
        )
        ser.close()

        # if connected, updates the status to reflect that

        fk_status.config(
            text="● Robot connected",
            fg="lime"
        )
        ik_status.config(
            text="● Robot connected",
            fg="lime"
        )
        robot_connected = True
        if send_to_arm.cget("state") == "disabled" and sendable_fk: # if sendable and connected, activates send buttons
            send_to_arm.config(state="normal")
        if send_to_arm_ik.cget("state") == "disabled" and sendable:
            send_to_arm_ik.config(state="normal")
    except:
        fk_status.config(
            text="● Robot disconnected",
            fg="red"
        )
        ik_status.config(
            text="● Robot disconnected",
            fg="red"
        )
        robot_connected = False
        if send_to_arm.cget("state") == "normal": # deactivates send buttons
            send_to_arm.config(state="disabled")
        if send_to_arm_ik.cget("state") == "normal":
            send_to_arm_ik.config(state="disabled")
    root.after(2000, check_robot_connection)


# custom button style using ttk
button_style = ttk.Style()
button_style.theme_use("classic")
button_style.configure(
    "custom_btn.TButton",
    background=ACCENT,
    foreground=FG_TEXT,
    padding=8,
    font=("Segoe UI", 12),
    borderwidth=0,
)

# custom style for back buttons using ttk
back_btn_style = ttk.Style()
back_btn_style.configure(
    "back_btn.TButton",
    background=BG_PANEL,
    foreground=ACCENT,
    padding=8,
    font=("Segoe UI", 12),
    borderwidth=0
)

# login frame:
login_frame = tk.Frame(app, bg=BG_PANEL)

login_content = tk.Frame(login_frame, bg=BG_PANEL)
login_content.place(relx=0.5, rely=0.5, anchor="center")

title = tk.Label(login_content, text="Log In",
                 font=("Helvetica", 20, "bold"),
                 bg=BG_PANEL, fg=FG_TEXT)
title.pack(pady=(0, 25))

username_txt = tk.Label(login_content,
                        text="Username",
                        font=("SegoeUI", 12),
                        fg=FG_TEXT,
                        bg=BG_PANEL
)
username_txt.pack()

username = tk.Entry(login_content, width=30,
                    font=("Segoe UI", 12),
                    bg="#2e2e2e", fg=FG_TEXT,
                    bd=0, insertbackground=FG_TEXT)
username.pack(pady=10)

password_txt = tk.Label(login_content,
                        text="Password",
                        font=("Segoe UI", 12),
                        fg=FG_TEXT,
                        bg=BG_PANEL
                        )
password_txt.pack()

password = tk.Entry(login_content, width=30,
                    font=("Segoe UI", 12), show="*",
                    bg="#2e2e2e", fg=FG_TEXT,
                    bd=0, insertbackground=FG_TEXT)
password.pack(pady=10)

login_btn = ttk.Button(login_content, text="Login",
                      width=25, style="custom_btn.TButton",
                      command=login)
login_btn.pack(pady=25)

create_btn = ttk.Button(login_content,
                        text="Create Account",
                        width=25,
                        style="custom_btn.TButton",
                        command=lambda: show_frame(create_frame))
create_btn.pack(pady=25)

wrongLogin = tk.Label(login_content, text="",
                      bg=BG_PANEL, fg=FG_TEXT)
wrongLogin.pack()

# create account frame:
create_frame = tk.Frame(app, bg=BG_PANEL)
create_frame.place(relwidth=1, relheight=1)

create_content = tk.Frame(create_frame, bg=BG_PANEL)
create_content.place(relx=0.5, rely=0.5, anchor="center")

ttk.Button(create_content,
                    text="←",
                    width=2, style="back_btn.TButton",
                    command=lambda: show_frame(login_frame)).pack(pady=10)

username_txt_cr = tk.Label(create_content,
                        text="Username",
                        font=("SegoeUI", 12),
                        fg=FG_TEXT,
                        bg=BG_PANEL
)
username_txt_cr.pack()

username_cr = tk.Entry(create_content, width=30,
                    font=("Segoe UI", 12),
                    bg="#2e2e2e", fg=FG_TEXT,
                    bd=0, insertbackground=FG_TEXT)
username_cr.pack(pady=10)

password_txt_cr = tk.Label(create_content,
                        text="Password",
                        font=("Segoe UI", 12),
                        fg=FG_TEXT,
                        bg=BG_PANEL
                        )
password_txt_cr.pack()

password_cr = tk.Entry(create_content, width=30,
                    font=("Segoe UI", 12), show="*",
                    bg="#2e2e2e", fg=FG_TEXT,
                    bd=0, insertbackground=FG_TEXT)
password_cr.pack(pady=10)

create_run_btn = ttk.Button(create_content, text="Create Account",
                      width=25, style="custom_btn.TButton",
                      command=create_func)
create_run_btn.pack(pady=25)

cr_result = tk.Label(create_content, text="",
                      bg=BG_PANEL, fg=FG_TEXT)
cr_result.pack()

# menu frame:
menu_frame = tk.Frame(app, bg=BG_PANEL)

menu_content = tk.Frame(menu_frame, bg=BG_PANEL)
menu_content.place(relx=0.5, rely=0.5, anchor="center")

menu_title = tk.Label(menu_content,
                      text="Kinematics Workspace",
                      font=("Helvetica", 20, "bold"),
                      bg=BG_PANEL, fg=FG_TEXT)
menu_title.pack(pady=(0, 30))

btn_fk = ttk.Button(menu_content, text="Forward Kinematics",
                   width=30, style="custom_btn.TButton",
                   command=open_fk)
btn_fk.pack(pady=10)

btn_ik = ttk.Button(menu_content, text="Inverse Kinematics",
                   width=30, style="custom_btn.TButton",
                   command=open_ik)
btn_ik.pack(pady=10)

# forwards kinematics frame:
fk_frame = tk.Frame(app, bg=BG_PANEL)

fk_left = tk.Frame(fk_frame, bg=BG_PANEL, width=400)
fk_left.pack(side="left", fill="y", padx=40)

back_btn_fk = ttk.Button(fk_left,
                    text="←",
                    width=2, style="back_btn.TButton",
                    command=lambda: show_frame(menu_frame))
back_btn_fk.pack(pady=10)

fk_right = tk.Frame(fk_frame, bg=BG_PANEL)
fk_right.pack(side="right", fill="both", expand=True, padx=40)



fk_title = tk.Label(fk_left, text="Forward Kinematics",
                    font=("Helvetica", 20, "bold"),
                    bg=BG_PANEL, fg=FG_TEXT)
fk_title.pack(pady=(0, 15))

degrees_flag = tk.BooleanVar()

degrees_check = tk.Checkbutton(fk_left,
                               text = "Use degrees",
                               variable=degrees_flag,
                               onvalue=True,
                               offvalue=False,
                               command=change_angle_info,
                               bg=BG_PANEL
                               )
degrees_check.pack()

info_label = tk.Label(fk_left, text="Angle range: -π/2 < θ < π/2",
                        bg=BG_PANEL, fg=FG_TEXT,
                        font=("Segoe UI", 12),
                        justify="center")
info_label.pack(pady=15)

theta_entries = []

for i in range(4): # loops through 1 to 4 and labels corresponding entries as that joint's angle
    tk.Label(fk_left, text=f"Joint {i+1} Angle",
             bg=BG_PANEL, fg=FG_TEXT,
             font=("Segoe UI", 12)).pack(pady=(0, 0))

    entry = tk.Entry(fk_left, width=25,
                     bg="#2e2e2e", fg=FG_TEXT,
                     bd=0, insertbackground=FG_TEXT)
    entry.pack(pady=(0, 10))
    theta_entries.append(entry)

roll_label = tk.Label(fk_left, text="End Effector Roll",
                      bg=BG_PANEL, fg=FG_TEXT,
                      font=("Segoe UI", 12))
roll_label.pack(pady=(15, 0))

roll_entry = tk.Entry(fk_left, width=25,
                      bg="#2e2e2e", fg=FG_TEXT,
                      bd=0, insertbackground=FG_TEXT)
roll_entry.pack(pady=(0, 5))

run_btn = ttk.Button(fk_left,
                    text="Calculate Forward Kinematics",
                    width=30, style="custom_btn.TButton",
                    command=run_fk)
run_btn.pack(pady=5)

result_label = tk.Label(fk_left, text="",
                        bg=BG_PANEL, fg=FG_TEXT,
                        font=("Segoe UI", 12),
                        justify="center")
result_label.pack(pady=15)

send_to_arm = tk.Button(fk_left,
                         text="Send to arm",
                         width=30,
                         bg="#0e0e0e",
                         fg="#1e1e1e",
                         bd=0,
                         highlightbackground=BG_PANEL,
                         command=lambda: send_angles_to_arm(last_thetas)
                        )
send_to_arm.pack()

if send_to_arm.cget("state") == "normal": # disables button by default
    send_to_arm.config(state="disabled")

fk_status = tk.Label(
    fk_left,
    text="● Robot disconnected",
    fg="red",
    bg=BG_PANEL,
    font=("Segoe UI", 10)
)
fk_status.pack(pady=10)

fig = Figure(figsize=(6, 6), dpi=100, facecolor=BG_PANEL)
ax = fig.add_subplot(111, projection="3d")
canvas = FigureCanvasTkAgg(fig, master=fk_right)
canvas.get_tk_widget().pack(fill="both", expand=True)

zero_thetas = [0, 0, 0, 0]
_, baseline_positions = forward_kinematics(dhs, zero_thetas)
draw_arm(baseline_positions, ax, canvas)

# inverse kinematics frame:
ik_frame = tk.Frame(app, bg=BG_PANEL)

ik_left = tk.Frame(ik_frame, bg=BG_PANEL, width=400)
ik_left.pack(side="left", fill="y", padx=40)

ik_right = tk.Frame(ik_frame, bg=BG_PANEL)
ik_right.pack(side="right", fill="both", expand=True, padx=40)

back_btn_ik = ttk.Button(ik_left,
                    text="←",
                    width=2, style="back_btn.TButton",
                    command=lambda: show_frame(menu_frame))
back_btn_ik.pack(pady=20)

ik_title = tk.Label(ik_left, text="Inverse Kinematics",
                    font=("Helvetica", 20, "bold"),
                    bg=BG_PANEL, fg=FG_TEXT)
ik_title.pack(pady=(0, 30))

ik_entries = {}

for label in ["X", "Y", "Z", "Roll"]: # loops through X, Y and Z to label entries
    tk.Label(ik_left, text=f"Target {label}",
             bg=BG_PANEL, fg=FG_TEXT,
             font=("Segoe UI", 12)).pack(pady=(5, 0))

    entry = tk.Entry(ik_left, width=25,
                     bg="#2e2e2e", fg=FG_TEXT,
                     bd=0, insertbackground=FG_TEXT)
    entry.pack(pady=(0, 10))
    ik_entries[label] = entry

ttk.Button(ik_left, text="Calculate Inverse Kinematics",
          width=30, style="custom_btn.TButton",
          command=run_ik).pack(pady=20)

ik_result = tk.Label(ik_left, text="",
                     bg=BG_PANEL, fg=FG_TEXT,
                     font=("Segoe UI", 12),
                     justify="center")
ik_result.pack(pady=20)


send_to_arm_ik = tk.Button(ik_left,
                         text="Send to arm",
                         width=30,
                         bg="#0e0e0e",
                         fg="#1e1e1e",
                         bd=0,
                         highlightbackground=BG_PANEL,
                         command=lambda: send_angles_to_arm(last_ik_thetas)
                        )
send_to_arm_ik.pack(pady=10)

if send_to_arm_ik.cget("state") == "normal":
    send_to_arm_ik.config(state="disabled")

sendable_result = tk.Label(ik_left,
                           text="",
                           bg=BG_PANEL, fg=FG_TEXT,
                           font=("Segoe UI", 12),
                           justify="center",
)
sendable_result.pack()

ik_status = tk.Label(
    ik_left,
    text="● Robot disconnected",
    fg="red",
    bg=BG_PANEL,
    font=("Segoe UI", 10)
)
ik_status.pack(pady=10)

fig_ik = Figure(figsize=(6, 6), dpi=100, facecolor=BG_PANEL)
ax_ik = fig_ik.add_subplot(111, projection="3d")
canvas_ik = FigureCanvasTkAgg(fig_ik, master=ik_right)
canvas_ik.get_tk_widget().pack(fill="both", expand=True)

for frame in (login_frame, menu_frame, fk_frame, ik_frame):
    frame.place(relwidth=1, relheight=1)

login_frame.lift()

check_robot_connection()
root.mainloop()

