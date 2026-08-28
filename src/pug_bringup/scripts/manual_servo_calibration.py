#!/usr/bin/env python3
import sys
import tkinter as tk

try:
    import rospy
    from ros_robot_controller.ros_robot_controller_sdk import Board
except ImportError:
    print(
        "Could not import ros_robot_controller_sdk. Make sure you have sourced your ROS workspace."
    )
    sys.exit(1)

# SERVO IDs (from pug_rl_node.py / hardware manual)
SERVO_IDS = {
    "FL_hip": 4,
    "FL_thigh": 5,
    "FL_calf": 6,
    "FR_hip": 1,
    "FR_thigh": 2,
    "FR_calf": 3,
    "BL_hip": 10,
    "BL_thigh": 11,
    "BL_calf": 12,
    "BR_hip": 7,
    "BR_thigh": 8,
    "BR_calf": 9,
}

# The theoretical straight-leg baselines from pug_rl_node.py _action_to_pwm
DEFAULT_PWMS = {
    "FL_hip": 500,
    "FL_thigh": 700,
    "FL_calf": 500,
    "FR_hip": 500,
    "FR_thigh": 300,
    "FR_calf": 500,
    "BL_hip": 500,
    "BL_thigh": 700,
    "BL_calf": 500,
    "BR_hip": 500,
    "BR_thigh": 300,
    "BR_calf": 500,
}


class ServoCalibrator:
    def __init__(self, master):
        self.master = master
        self.master.title("ROSPug 12-Servo Calibrator")

        self.board = Board()
        self.board.enable_reception()
        print("Connected to Board (STM32) successfully.")

        # Turn on torque and set default baseline over 1.0 seconds
        print("Moving to default theoretical baselines...")
        for name, sid in SERVO_IDS.items():
            self.board.bus_servo_set_position(1.0, [[sid, DEFAULT_PWMS[name]]])

        self.sliders = {}
        row = 0

        # Layout sliders
        for leg in ["FL", "FR", "BL", "BR"]:
            tk.Label(
                self.master, text=f"--- {leg} LEG ---", font=("Helvetica", 12, "bold")
            ).grid(row=row, column=0, columnspan=2, pady=(10, 0))
            row += 1
            for joint in ["hip", "thigh", "calf"]:
                name = f"{leg}_{joint}"
                tk.Label(self.master, text=name).grid(
                    row=row, column=0, sticky="e", padx=10
                )

                frame = tk.Frame(self.master)
                frame.grid(row=row, column=1, pady=2, sticky="w")

                btn_minus = tk.Button(
                    frame,
                    text="-",
                    width=2,
                    font=("Helvetica", 10, "bold"),
                    command=lambda n=name: self.adjust(n, -1),
                )
                btn_minus.pack(side=tk.LEFT, padx=5)

                slider = tk.Scale(
                    frame,
                    from_=0,
                    to=1000,
                    orient=tk.HORIZONTAL,
                    length=400,
                    command=lambda val, n=name: self.on_slide(n, val),
                )
                slider.set(DEFAULT_PWMS[name])
                slider.pack(side=tk.LEFT)
                self.sliders[name] = slider

                btn_plus = tk.Button(
                    frame,
                    text="+",
                    width=2,
                    font=("Helvetica", 10, "bold"),
                    command=lambda n=name: self.adjust(n, 1),
                )
                btn_plus.pack(side=tk.LEFT, padx=5)

                row += 1

        # Button to print current config
        btn = tk.Button(
            self.master,
            text="Print Current Values",
            command=self.print_values,
            font=("Helvetica", 12, "bold"),
            bg="lightblue",
        )
        btn.grid(row=row, column=0, columnspan=2, pady=20)

    def adjust(self, name, delta):
        slider = self.sliders[name]
        new_val = int(slider.get()) + delta
        if 0 <= new_val <= 1000:
            slider.set(new_val)
            # slider.set() automatically fires the on_slide command to update hardware

    def on_slide(self, name, val):
        pwm = int(val)
        sid = SERVO_IDS[name]
        # Duration 0.05s (50ms) to make the slider responsive but not overwhelm the UART bus
        self.board.bus_servo_set_position(0.05, [[sid, pwm]])

    def print_values(self):
        print("\n=== CURRENT PERFECT PWM BASELINES ===")
        print("Copy these values or use them to calculate your exact neutral offsets:")
        for name, slider in self.sliders.items():
            print(f"'{name}': {slider.get()},")
        print("======================================\n")


if __name__ == "__main__":
    rospy.init_node("servo_calibrator", anonymous=True)
    root = tk.Tk()
    app = ServoCalibrator(root)
    root.mainloop()
