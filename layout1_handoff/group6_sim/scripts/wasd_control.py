import teleop_twist_keyboard as teleop

teleop.moveBindings = {
    "w": (1, 0, 0, 0),
    "s": (-1, 0, 0, 0),
    "a": (0, 0, 0, 1),
    "d": (0, 0, 0, -1),
    " ": (0, 0, 0, 0),
    "k": (0, 0, 0, 0),
}
teleop.speedBindings = {
    "q": (1.1, 1.1),
    "z": (0.9, 0.9),
}
teleop.msg = """
WASD control
W / S: forward / backward
A / D: turn left / right
SPACE / K: stop
Q / Z: increase / decrease speed
Ctrl+C: exit
"""

if __name__ == "__main__":
    teleop.main()
