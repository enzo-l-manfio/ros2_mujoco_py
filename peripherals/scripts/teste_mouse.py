from pynput import mouse


def on_mouse_move(x, y):
    print(f'mouse: ({x}, {y})')


with mouse.Listener(on_move=on_mouse_move) as listener:
    listener.join()