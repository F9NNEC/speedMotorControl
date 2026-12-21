def parse_line(line):
    """Ubah satu baris teks dari ESP32 menjadi dict. Kembalikan None jika baris tidak valid."""
    line = line.strip()
    if not line:
        return None
    parts = line.split(",")
    kind = parts[0]
    try:
        if kind == "D" and len(parts) == 5:
            return {"type": "data", "t_ms": int(parts[1]), "setpoint": float(parts[2]),
                    "rpm": float(parts[3]), "pwm": int(parts[4])}
        if kind == "O" and len(parts) == 3:       # RPM encoder optik: O,ms,rpm
            return {"type": "data2", "t_ms": int(parts[1]), "rpm2": float(parts[2])}
        if kind == "P" and len(parts) == 5:
            return {"type": "params", "setpoint": float(parts[1]), "kp": float(parts[2]),
                    "ki": float(parts[3]), "kd": float(parts[4])}
        if kind == "S" and len(parts) == 2:
            return {"type": "status", "running": parts[1] == "1"}
    except ValueError:
        return None
    return None


ALLOWED_COMMANDS = {"SP", "KP", "KI", "KD", "RUN", "STOP", "GET", "SAVE"}


def make_command(name, value=None):
    """Susun satu baris perintah untuk ESP32, contoh: make_command('SP', 150) -> 'SP,150\\n'."""
    if name not in ALLOWED_COMMANDS:
        raise ValueError(f"Perintah tidak dikenal: {name}")
    if value is None:
        return f"{name}\n"
    return f"{name},{value:g}\n"


if __name__ == "__main__":
    # --- tes parser ---
    assert parse_line("D,12050,100.0,98.7,142\r\n") == {
        "type": "data", "t_ms": 12050, "setpoint": 100.0, "rpm": 98.7, "pwm": 142}
    assert parse_line("O,12050,88.1\r\n") == {"type": "data2", "t_ms": 12050, "rpm2": 88.1}
    assert parse_line("P,100.0,1.2,1.5,0.02") == {
        "type": "params", "setpoint": 100.0, "kp": 1.2, "ki": 1.5, "kd": 0.02}
    assert parse_line("S,1") == {"type": "status", "running": True}
    assert parse_line("S,0") == {"type": "status", "running": False}

    assert parse_line("D,12") is None
    assert parse_line("D,abc,1,2,3") is None
    assert parse_line("O,12") is None
    assert parse_line("O,abc,1") is None
    assert parse_line("# debug dari ESP32") is None
    assert parse_line("") is None

    assert make_command("SP", 150) == "SP,150\n"
    assert make_command("KD", 0.02) == "KD,0.02\n"
    assert make_command("RUN") == "RUN\n"
    print("Semua tes lulus")