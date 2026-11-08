import selectors
import evdev
from evdev import ecodes


def find_pointer_devices():
    devs = []
    for path in evdev.list_devices():
        dev = evdev.InputDevice(path)
        caps = dev.capabilities()
        rel = caps.get(ecodes.EV_REL, [])
        abs_codes = [c[0] for c in caps.get(ecodes.EV_ABS, [])]
        has_rel = ecodes.REL_X in rel and ecodes.REL_Y in rel
        has_abs = ecodes.ABS_X in abs_codes and ecodes.ABS_Y in abs_codes
        print(f'{dev.path}: {dev.name!r}  rel={has_rel} abs={has_abs}')
        if has_rel or has_abs:
            devs.append(dev)
    return devs


devices = find_pointer_devices()
if not devices:
    raise SystemExit('No pointer device found. Is /dev/input mapped in the container?')

sel = selectors.DefaultSelector()
for dev in devices:
    sel.register(dev, selectors.EVENT_READ)

print('Listening... move the mouse (Ctrl+C to stop)')
while True:
    for key, _ in sel.select():
        dev = key.fileobj
        for ev in dev.read():
            if ev.type == ecodes.EV_REL and ev.code in (ecodes.REL_X, ecodes.REL_Y):
                axis = 'X' if ev.code == ecodes.REL_X else 'Y'
                print(f'{dev.name}: rel {axis} {ev.value:+d}')
            elif ev.type == ecodes.EV_ABS and ev.code in (ecodes.ABS_X, ecodes.ABS_Y):
                axis = 'X' if ev.code == ecodes.ABS_X else 'Y'
                print(f'{dev.name}: abs {axis} {ev.value}')