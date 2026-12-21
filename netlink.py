import socket
import threading
import time

from protocol import parse_line

HEARTBEAT_S = 1.0         # laptop mengirim "GET" tiap detik sebagai tanda masih hidup
LOST_AFTER_S = 3.0        # tidak ada balasan selama ini = dianggap terputus
CONNECT_TIMEOUT_S = 3.0   # batas menunggu balasan pertama


class NetLink:
    """Komunikasi UDP laptop <-> ESP32 (antarmuka sama dengan versi sebelumnya:
    connect, disconnect, send, dan pesan masuk lewat 'inbox').

    UDP tidak punya konsep "tersambung", jadi:
    - laptop mengirim 'GET' tiap detik (detak jantung), ESP32 membalas;
    - "connected" baru dikirim ke GUI setelah ADA BALASAN dari ESP32;
    - jika tidak ada balasan LOST_AFTER_S detik -> "disconnected";
    - jika ESP32 kembali (misalnya reset), tersambung lagi otomatis tanpa klik.

    ESP32 mempelajari alamat laptop dari paket yang masuk, jadi port lokal laptop
    boleh acak. Isi local_port hanya jika memang ingin port tetap (mis. 5001).
    """

    def __init__(self, inbox, local_port=None):
        self.inbox = inbox
        self.local_port = local_port
        self.sock = None
        self.addr = None
        self.thread = None
        self._stop = threading.Event()

    def connect(self, host, port):
        """Mulai komunikasi UDP dengan ESP32 di host:port."""
        self.disconnect()
        self._stop.clear()
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            if self.local_port is not None:
                sock.bind(("0.0.0.0", int(self.local_port)))
            sock.settimeout(0.2)
        except OSError as e:
            self.inbox.put({"type": "error", "text": f"Gagal membuka socket UDP ({e})"})
            return
        self.addr = (host, int(port))
        self.sock = sock
        self.thread = threading.Thread(target=self._run, args=(sock, self.addr), daemon=True)
        self.thread.start()

    def disconnect(self):
        """Hentikan komunikasi UDP."""
        self._stop.set()
        t = self.thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=1.0)          # recvfrom berhenti menunggu tiap 0,2 detik
        self.thread = None
        self.sock = None

    def send(self, text):
        """Kirim satu baris perintah. True jika berhasil dikirim dari laptop (belum tentu sampai)."""
        s, addr = self.sock, self.addr
        if s is None or addr is None:
            return False
        try:
            s.sendto(text.encode("utf-8"), addr)
            return True
        except OSError:
            return False

    def _run(self, sock, addr):
        connected = False
        t_start = time.time()
        last_rx = 0.0
        next_hb = 0.0
        try:
            while not self._stop.is_set():
                now = time.time()
                if now >= next_hb:
                    try:
                        sock.sendto(b"GET\n", addr)
                    except OSError:
                        pass
                    next_hb = now + HEARTBEAT_S

                try:
                    data, _ = sock.recvfrom(2048)
                except socket.timeout:
                    data = None
                except ConnectionError:      # "port tujuan tertutup" (ICMP): anggap belum ada balasan
                    data = None
                except OSError:
                    break

                now = time.time()
                if data:
                    last_rx = now
                    if not connected:
                        connected = True
                        self.inbox.put({"type": "connected"})
                    for line in data.decode("utf-8", errors="replace").splitlines():
                        msg = parse_line(line)
                        if msg:
                            self.inbox.put(msg)
                elif connected and now - last_rx > LOST_AFTER_S:
                    connected = False
                    self.inbox.put({"type": "disconnected"})
                elif not connected and last_rx == 0.0 and now - t_start > CONNECT_TIMEOUT_S:
                    self.inbox.put({"type": "error",
                                    "text": f"Tidak ada balasan dari {addr[0]}:{addr[1]} (cek Wi-Fi dan IP)"})
                    return
        finally:
            try:
                sock.close()
            except OSError:
                pass
            if connected and self._stop.is_set():
                self.inbox.put({"type": "disconnected"})