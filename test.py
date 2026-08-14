import sys
import termios
import tty

value = 0
step = 1


def get_key():
  """Waits for and returns a single keypress, handling ANSI escape sequences."""
  fd = sys.stdin.fileno()
  old_settings = termios.tcgetattr(fd)
  try:
    tty.setraw(fd)
    ch = sys.stdin.read(1)
    # Arrow keys start with an escape sequence '\x1b' followed by '[' and a letter
    if ch == "\x1b":
      ch2 = sys.stdin.read(1)
      ch3 = sys.stdin.read(1)
      if ch2 == "[":
        if ch3 == "A":
          return "UP"
        elif ch3 == "B":
          return "DOWN"
    elif ch == "\x7f" or ch == "\x1b":  # Handle escape/quit
      return "ESC"
  finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
  return ch


print("Press Up or Down arrow keys. Press 'q' or ESC to exit.")

while True:
  key = get_key()
  if key == "UP":
    value += step
    print(f"\rValue: {value}   ", end="", flush=True)
  elif key == "DOWN":
    value -= step
    print(f"\rValue: {value}   ", end="", flush=True)
  elif key == "ESC" or key == "q":
    print("\nExiting...")
    break

