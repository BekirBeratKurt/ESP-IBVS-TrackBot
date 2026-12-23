# ESP-IBVS-TrackBot — ESP32-CAM Firmware

**IBVS (Image-Based Visual Servoing)** tabanlı nesne takip prototipinin ESP32-CAM firmware'i.

2 eksenli (pan / tilt) bir robot bileğin ucundaki ESP32-CAM, görüntüyü Wi-Fi üzerinden MJPEG olarak yayınlar. PC tarafındaki görüntü işleme yazılımı hedefi bulur ve hedefin görüntü merkezine göre normalize hatasını UART üzerinden ESP'ye gönderir. **PID kontrolcü ESP üzerinde çalışır** ve servoları sürer.

```
 ┌──────────── PC ─────────────┐   Wi-Fi: MJPEG    ┌──────── ESP32-CAM ────────┐
 │ görüntü işleme / arayüz  ◄──┼───────────────────┼── kamera                  │
 │ hedef tespiti → (ex, ey)    │                   │                           │
 │            $E,ex,ey ────────┼──── UART ────────►│ uart_comm → tracker (PID) │
 │           ◄── $ST, $OK ...  │   (USB-TTL)       │   → actuator → servolar   │
 └─────────────────────────────┘                   └───────────────────────────┘
```

- Wi-Fi sadece görüntüye ayrılır. Kontrol verisi kablolu UART hattından gider; bu, gecikmeyi düşürür ve kontrolü daha kararlı yapar.
- PC tarafı (görüntü işleme ve kontrol arayüzü) ayrı bir depodadır. Bu depo sadece firmware'i içerir.

## Özellikler

- **MJPEG stream** (port 81) + tek kare `/capture` + durum JSON'u `/status` (port 80). Kamera her zaman en güncel kareyi verir.
- **mDNS:** IP yerine `http://trackbot.local` ile erişim.
- **UART protokolü:** NMEA benzeri ASCII, opsiyonel XOR checksum, 115200 baud.
- **PID takip:**
  - Hız tabanlı (varsayılan) ya da konum tabanlı kontrol, Kconfig'den seçilir.
  - Anti-windup, filtrelenmiş türev terimi ve deadband.
- **Yumuşak hareket:** tüm hareketlerde hız sınırı (varsayılan 75 °/s).
- **Hedef kaybı ve timeout:** kamera son konumda bekler, hedef 5 s görünmezse başlangıç konumuna yavaşça döner.
- **PID kazançları çalışırken ayarlanır** (`$P` komutu) ve flash'a (NVS) kaydedilir.
- **Hata takibi:** 7 bitlik hata bitmask'i. Hata LED'leri ve UART durum mesajlarıyla bildirilir.
- **Python test aracı:** [tools/uart_test.py](tools/uart_test.py)

## Donanım

| Öğe | Değer |
|---|---|
| Kart | AI-Thinker ESP32-CAM (OV2640, 4 MB PSRAM, 4 MB flash) |
| Servolar | 2× SG90 (50 Hz, 500–2400 µs) |
| PC bağlantısı | USB-TTL dönüştürücü (flash, log ve komut aynı hattan) + Wi-Fi |

### Bağlantılar

| Bağlantı | GPIO | Not |
|---|---|---|
| Pan servo sinyal | 14 | |
| Tilt servo sinyal | 15 | SD kart kullanılmaz |
| USB-TTL RX ← ESP TX | 1 | UART0 |
| USB-TTL TX → ESP RX | 3 | UART0 |
| `LED_VIDEO` (Wi-Fi / IP / server / kamera hataları) | 12 | LED + 1–2.2 kΩ direnç, katot GND'ye. Strapping pini: bu pine pull-up bağlamayın |
| `LED_COMM` (UART hatası) | 13 | LED + direnç |
| `LED_ACT` (servo hataları) | 2 | LED + direnç |
| Stream göstergesi | 4 | Kart üstündeki beyaz flaş LED, PWM ile kısık |

> **Servoları ayrı bir 5 V kaynaktan besleyin ve GND'leri ortak yapın.** ESP'nin 5 V hattından beslenen servolar Wi-Fi yayını sırasında brownout reset'e yol açar.

### Mekanizma limitleri

| Eksen | Aralık | Başlangıç | Yön |
|---|---|---|---|
| Pan | 0°–180° | 90° | 0° = mekanizmanın sağı |
| Tilt | 10°–140° | 90° | 10° = en yukarı, 140° = en aşağı |

## Kurulum

**Gereken:** [ESP-IDF v5.4.x](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/get-started/index.html)

Bağımlılıklar (`esp32-camera`, `mdns`) ilk derlemede component manager tarafından otomatik indirilir.

```bash
idf.py set-target esp32
idf.py menuconfig
idf.py build
idf.py -p COM5 flash
```

### menuconfig'de yapılması gerekenler

`sdkconfig` depoya eklenmediği için yeni bir klonda aşağıdakileri ayarlayın:

| Menü | Ayar |
|---|---|
| `Component config → ESP PSRAM` | **Support for external, SPI-connected RAM** açık (kamera kare tamponları PSRAM'de) |
| `Serial flasher config` | Flash size: **4 MB** |
| `Partition Table` | **Single factory app (large), no OTA** (uygulama ~1.05 MB) |
| `TrackBot Project Configuration → Wifi Settings` | **SSID** ve **şifre** |
| `Component config → ESP System Settings` | CPU frekansı 240 MHz (önerilir) |

### Flash notu

AI-Thinker kartında otomatik download modu yoktur. Kart ESP32-CAM-MB gibi bir otomatik reset devresi olmadan bağlıysa:

1. **GPIO0'ı GND'ye bağlayın.**
2. **RST'ye basın** ve flash'layın.
3. Flash bitince GPIO0'ı ayırıp tekrar RST'ye basın.

`Invalid head of packet` hatası, kartın download modunda olmadığını gösterir.

## Proje Ayarları (`TrackBot Project Configuration`)

| Menü | Başlıca ayarlar (varsayılan) |
|---|---|
| Wifi Settings | SSID, şifre, deneme sayısı (20), hostname (`trackbot`) |
| Camera Settings | Çözünürlük (QVGA 320×240), JPEG kalitesi (12), dikey çevirme, yatay aynalama |
| Servo Settings | Pinler (14 / 15), pulse aralığı (500–2400 µs), eksen limitleri, başlangıç açısı (90°), sweep testi |
| UART Settings | Baud (115200), takip timeout'u (1000 ms, 0 = kapalı) |
| Tracker Settings | Kontrol modu (hız tabanlı), her mod için PID kazançları, deadband (0.03), maks. hız (75 °/s), başlangıca dönüş hızı (30 °/s) ve gecikmesi (5000 ms), eksen yönlerini ters çevirme |
| Web Server Settings | Kontrol portu (80), stream portu (81) |
| Status LED Settings | LED pinleri, stream LED parlaklığı (%10), LED demo modu |

- Ondalıklı ayarlar (PID kazançları, deadband) metin olarak girilir, örneğin `"40.0"`.
- **Sweep testi** (`Servo Settings`) açıkken servolar sırayla limitlere gider. Pulse aralığı ve limitleri doğrulamak için kullanılır; normal çalışmada kapalı olmalıdır.

## Kullanım

### Görüntü

| Adres | İçerik |
|---|---|
| `http://trackbot.local/` | Tarayıcı test sayfası (stream + durum) |
| `http://trackbot.local:81/stream` | MJPEG stream; OpenCV ile `cv2.VideoCapture(url)` |
| `http://trackbot.local/capture` | Tek JPEG kare |
| `http://trackbot.local/status` | Durum JSON'u: hata maskesi, FPS, çözünürlük, IP, RSSI, bellek, çalışma süresi |

- Stream aynı anda tek istemciye hizmet verir.
- mDNS çalışmayan ağlarda açılış log'undaki IP adresini kullanın.

### UART protokolü

Format: `$<komut>[,<alan>...][*<checksum>]\n`

- Checksum, `$` ile `*` arasındaki byte'ların XOR'udur ve 2 haneli hex olarak yazılır. PC → ESP yönünde opsiyoneldir.
- Log satırları da aynı hattan gelir. Protokol mesajları her zaman `$` ile başlar.

| Komut | Örnek | Anlamı | Cevap |
|---|---|---|---|
| `E` | `$E,0.125,-0.340` | Hedef görüldü, normalize hata (`[-1, 1]`; +x sağ, +y aşağı) | — |
| `N` | `$N` | Hedef yok | — |
| `A` | `$A,45,120` | Manuel açı (pan, tilt) | `$OK,A` |
| `H` | `$H` | Başlangıç konumu | `$OK,H` |
| `T` | `$T` | Takip moduna geç | `$OK,T` |
| `S` | `$S` | Durum iste | `$ST,...` |
| `P` | `$P,X,40,0,0` | Pan (`X`) / tilt (`Y`) kazançlarını ayarla ve kaydet | `$OK,P` |
| `P` | `$P,X` | Kazançları sor | `$PV,X,kp,ki,kd` |
| `P` | `$P,D` | Varsayılan kazançlara dön | `$OK,P` |

Normalize hata şöyle hesaplanır:
```
ex = (cx - W/2) / (W/2)
ey = (cy - H/2) / (H/2)
```

**Durum mesajı:** `$ST,<hata bitmask hex>,<mod>,<pan>,<tilt>`
- Değişiklikte hemen, değişiklik olmasa da saniyede bir gönderilir.
- Mod: `0` MANUAL, `1` TRACK, `2` HOME, `3` TIMEOUT.

**Hata cevabı:** `$ERR,<FORMAT|CHECKSUM|UNKNOWN|RANGE|BUSY>`

**Takip davranışı:**
- PC her kare için `$E` ya da `$N` göndermelidir; en az ~7 Hz, tercihen 15 Hz ve üstü. Hız tabanlı modda 150 ms'den eski hata uygulanmaz.
- Takip modunda 1 s boyunca mesaj gelmezse mod TIMEOUT olur. Hedef son görüldükten 5 s sonra kamera başlangıç konumuna döner.

### Test aracı

```bash
pip install pyserial
python tools/uart_test.py COM5
```

- Log satırlarını ve protokol mesajlarını okunur şekilde gösterir.
- Komut gönderir: `e 0.2 -0.1`, `a 45 120`, `h`, `t`, `s`, `p x 40 0 0`.
- Sahte hedef akışı üretir: `fake`.
- Seri port aynı anda tek programca açılabilir. Bu araç ya da PC arayüzü açıkken `idf.py monitor` kapalı olmalıdır.

## Hata Göstergeleri

| Bit | Değer | Hata | LED | Desen |
|---|---|---|---|---|
| 0 | `0x01` | `WIFI_ERROR` | `LED_VIDEO` | Hızlı yanıp sönme |
| 1 | `0x02` | `GOT_IP_ERROR` | `LED_VIDEO` | Çift flaş |
| 2 | `0x04` | `SERVER_ERROR` | `LED_VIDEO` | Yavaş yanıp sönme |
| 3 | `0x08` | `CAMERA_INIT_ERROR` | `LED_VIDEO` | Sürekli yanık (öncelikli) |
| 4 | `0x10` | `UART_INIT_ERROR` | `LED_COMM` | Sürekli yanık |
| 5 | `0x20` | `PAN_SERVO_INIT_ERROR` | `LED_ACT` | Hızlı yanıp sönme |
| 6 | `0x40` | `TILT_SERVO_INIT_ERROR` | `LED_ACT` | Yavaş yanıp sönme (ikisi birden hatalıysa sürekli yanık) |

- Normal çalışmada hata LED'lerinin hepsi sönüktür.
- Açılışta lamba testi olarak tüm hata LED'leri ~300 ms yanar.
- Açılışta Wi-Fi bağlanana kadar `0x03` görmek normaldir.

## Mimari

```
main/            main.c: NVS, topic'ler, task'ların başlatılması; Kconfig.projbuild
libs/
 ├─ device_state_tracker/   hata bitmask'i, hata LED'leri, stream LED'i
 ├─ communicator/           mutex korumalı pub/sub (orb_advertise / orb_publish / orb_copy) + topics.h
 ├─ custom_wifi/            STA bağlantısı, yeniden deneme, mDNS
 ├─ camera_driver/          OV2640 init, stream ve capture handler'ları
 ├─ http_web_server/        port 80 / 81 sunucuları, /status
 ├─ uart_comm/              protokol ayrıştırma, timeout, $ST
 ├─ tracker/                PID, hız sınırı, hedef kaybı / başlangıca dönüş, NVS kazançları
 └─ actuator_control/       MCPWM ile servo sürme, açı → pulse, limitler
tools/uart_test.py          PC tarafı UART test aracı
```

**Görevler arası veri akışı (topic'ler):**

```
uart_comm ── tracking_error, control_mode, pid_command ──► tracker
tracker   ── servo_setpoint ──► actuator_control ── servo_state ──► uart_comm ($ST)
tracker   ── pid_gains ──► uart_comm ($PV, $OK,P)
```

- Servolara komut veren tek modül `tracker`'dır.
- Kontrol tarafındaki task'lar (`uart_comm`, `tracker`, `actuator`) core 1'de çalışır. Wi-Fi ve kamera ağırlıklı olarak core 0'dadır.
