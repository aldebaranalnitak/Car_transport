"""CanMV K230: read the red letter on the stationary card and report it by UART."""
from letter_templates import TEMPLATES

TX_PIN = 11                  # K230 IO number, confirm on the actual board
CARD_ROI = (80, 60, 160, 120) # x, y, width, height on a 320x240 image
RED_LAB = (15, 85, 24, 127, -15, 127)
MIN_GLYPH_HEIGHT = 18
MAX_MISMATCH = 78
MIN_LEAD = 16


def differences(bits):
    count = 0
    while bits:
        bits &= bits - 1
        count += 1
    return count


def classify(rows):
    scores = []
    for letter, template in TEMPLATES.items():
        score = sum(differences(a ^ b) for a, b in zip(rows, template))
        scores.append((score, letter))
    scores.sort()
    best, runner_up = scores[:2]
    if best[0] <= MAX_MISMATCH and runner_up[0] - best[0] >= MIN_LEAD:
        return best[1]
    return "?"


def read_card(frame):
    blobs = frame.find_blobs(
        [RED_LAB], roi=CARD_ROI, pixels_threshold=50,
        area_threshold=80, merge=True, margin=2
    )
    if not blobs:
        return "?"
    x, y, w, h = max(blobs, key=lambda blob: blob.pixels()).rect()
    rx, ry, rw, rh = CARD_ROI
    if (h < MIN_GLYPH_HEIGHT or w * 3 < h or w > h or
            x <= rx or y <= ry or x + w >= rx + rw or y + h >= ry + rh):
        return "?"

    rows = []
    for row in range(24):
        bits = 0
        py = y + ((2 * row + 1) * h) // 48
        for col in range(16):
            px = x + ((2 * col + 1) * w) // 32
            r, g, b = frame.get_pixel(px, py)
            if r >= 65 and r - max(g, b) >= 32:
                bits |= 1 << col
        rows.append(bits)
    return classify(rows)


def main():
    import time
    from machine import FPIOA, UART
    from media.media import MediaManager
    from media.sensor import Sensor

    FPIOA().set_function(TX_PIN, FPIOA.UART2_TXD)
    uart = UART(UART.UART2, baudrate=115200, bits=UART.EIGHTBITS,
                parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)
    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=320, height=240)
    sensor.set_pixformat(Sensor.RGB565)
    MediaManager.init()
    try:
        sensor.run()
        while True:
            letter = read_card(sensor.snapshot())
            uart.write(("$" + letter + "\n").encode())
            time.sleep_ms(100)
    finally:
        sensor.stop()
        MediaManager.deinit()
        uart.deinit()


if __name__ == "__main__":
    main()
