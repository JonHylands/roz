"""The range sensors' regions of interest (head firmware 5, registers 58-67; head/main.py), task 4.

Each VL53L1X sees through a 16 x 16 array of SPADs; its region of interest (ROI) is the part of the
array it uses, given by a centre SPAD and a size. The SPADs are numbered as in the table in
head/vl53l1x.py set_roi: 128-255 are the table's upper 8 rows, 0-127 its lower 8, and the centre is
the SPAD up and right of the region's middle. ST's people-counting example splits the array into
left and right halves centred on 167 and 231, as this numbering gives.

The presets name halves of that table, not where they look: the lens turns the image over, and
the sensor's mounting on the head may turn it again. Which half looks at the floor is what the
card test finds (tools/range_roi.py). Roz.RANGE_ROI sets them at start-up.
"""

ADDRESS = 58               # the front's centre; then its size, then the front left's, and so on
MIN_HEAD_VERSION = 5
SENSORS = ('Front', 'FrontLeft', 'FrontRight', 'Left', 'Right')   # the range registers' order
DEFAULT = (199, 0xFF)      # the whole array, 16 x 16: the head's start-up ROI


def size_byte(width, height):
    """The size as the sensor keeps it (register 0x80): (height - 1) << 4 | (width - 1)."""
    return ((height - 1) << 4) | (width - 1)


def width_height(size):
    return (size & 15) + 1, (size >> 4) + 1


PRESETS = {
    'full': DEFAULT,
    'top': (195, size_byte(16, 8)),       # the table's upper 8 rows
    'bottom': (60, size_byte(16, 8)),     # its lower 8
    'left': (167, size_byte(8, 16)),      # its left 8 columns
    'right': (231, size_byte(8, 16)),     # its right 8
}


def fits(centre, size):
    """Does the region fit on the array, at least 4 x 4? The same rule as head/main.py roi_fits,
    which refuses one that doesn't."""
    width, height = width_height(size)
    if width < 4 or height < 4 or not 0 <= centre <= 255:
        return False
    if centre >= 128:
        column, row = (centre - 128) // 8, (centre - 128) % 8      # row 0 is the table's top row
    else:
        column, row = (127 - centre) // 8, 8 + (127 - centre) % 8
    left = column - width // 2
    top = row - (height - 1) // 2
    return left >= 0 and left + width <= 16 and top >= 0 and top + height <= 16


def parse(text):
    """A preset name, or WIDTHxHEIGHT@CENTRE (e.g. 16x8@195): (centre, size). ValueError if neither,
    or if it does not fit on the array."""
    if text in PRESETS:
        return PRESETS[text]
    try:
        dims, centre = text.split('@')
        width, height = (int(v) for v in dims.lower().split('x'))
        roi = int(centre), size_byte(width, height)
    except ValueError:
        raise ValueError('{!r}: not a preset ({}) or WIDTHxHEIGHT@CENTRE'.format(text, ', '.join(PRESETS)))
    if not 1 <= width <= 16 or not 1 <= height <= 16 or not fits(*roi):
        raise ValueError('{!r} does not fit on the 16 x 16 array'.format(text))
    return roi


def describe(centre, size):
    """e.g. '16x8@195 (top)'."""
    width, height = width_height(size)
    names = [name for name, roi in PRESETS.items() if roi == (centre, size)]
    return '{}x{}@{}{}'.format(width, height, centre, ' ({})'.format(names[0]) if names else '')


def address(sensor):
    return ADDRESS + 2 * SENSORS.index(sensor)


def read_all(interface, device_id):
    """{sensor: (centre, size)} from the head."""
    data = interface.read_data(device_id, ADDRESS, 2 * len(SENSORS))
    return {name: (data[2 * i], data[2 * i + 1]) for i, name in enumerate(SENSORS)}


def write(interface, device_id, sensor, roi):
    interface.write_data(device_id, address(sensor), bytes(roi))
