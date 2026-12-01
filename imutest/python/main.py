import time

from arduino.app_utils import App


def loop():
    time.sleep(10)


App.run(user_loop=loop)
