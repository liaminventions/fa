import fcntl
import os
import sys
import termios
import tty


def setup_nonblocking():
  """Configures stdin to be raw and non-blocking."""
  fd = sys.stdin.fileno()
  old_settings = termios.tcgetattr(fd)
  old_flags = fcntl.fcntl(fd, fcntl.F_GETFL)
  fcntl.fcntl(fd, fcntl.F_SETFL, old_flags | os.O_NONBLOCK)
  tty.setraw(fd)
  return fd, old_settings, old_flags


def restore_terminal(fd, old_settings, old_flags):
  """Restores original terminal settings and blocking flags."""
  termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
  fcntl.fcntl(fd, fcntl.F_SETFL, old_flags)


def get_key_nonblocking(fd):
  """Attempts to read a key instantly and clears the buffer to prevent lag."""
  try:
    ch = sys.stdin.read(1)
    if not ch:
      return None

    # Handle ANSI escape sequences for arrow keys (\x1b [ A/B)
    if ch == "\x1b":
      ch2 = sys.stdin.read(1) or ""
      ch3 = sys.stdin.read(1) or ""
      # Clear out any leftover junk in the input buffer right after an escape sequence
      try:
        while sys.stdin.read(1):
          pass
      except IOError:
        pass

      if ch2 == "[":
        if ch3 == "A":
            return "UP"
        elif ch3 == "B":
            return "DOWN"
        elif ch3 == "C":
            return "RIGHT"
        elif ch3 == "D":
            return "LEFT"
        return "ESC"

    if ch.lower() == "q":
      return "QUIT"
  except IOError:
    return None
  return None

