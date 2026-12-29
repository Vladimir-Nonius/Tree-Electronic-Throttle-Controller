//! USB: последовательный порт для программы `bench.py` (`docs/communication.ru.md`).
//!
//! Между циклом управления и USB стоят две очереди кадров. Цикл кладёт и берёт, не ожидая. Здесь, в свободное от цикла время,
//! кадры упаковывают, передают и принимают.
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_futures::join::join3;
use embassy_futures::select::select3;
use embassy_futures::yield_now;
use embassy_stm32::usb::{self, Driver};
use embassy_stm32::{Peri, bind_interrupts, peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_usb::class::cdc_acm::{CdcAcmClass, ControlChanged, Receiver, Sender, State};
use embassy_usb::{Builder, Handler};
use tetc_core::safety::communication::Link;
use tetc_core::safety::communication::frame::{Frame, FrameReceiver, WIRE_BYTES};
use tetc_core::safety::limits::USB_QUEUE_FRAMES;

bind_interrupts!(struct Interrupts {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

type Bus<'d> = Driver<'d, peripherals::USB_OTG_FS>;

static TO_COMPUTER: Channel<CriticalSectionRawMutex, Frame, USB_QUEUE_FRAMES> = Channel::new();
/// Кадров с командами немного: движение приходит кадром на 20 мс.
static FROM_COMPUTER: Channel<CriticalSectionRawMutex, Frame, 8> = Channel::new();
/// Программа на компьютере открыла порт.
static PORT_OPEN: AtomicBool = AtomicBool::new(false);
/// Компьютер молчит дольше 3 мс: кабель отключён или компьютер уснул.
static BUS_ASLEEP: AtomicBool = AtomicBool::new(false);

/// Очереди со стороны цикла управления.
pub struct UsbLink;

impl Link for UsbLink {
    fn connected(&self) -> bool {
        PORT_OPEN.load(Ordering::Relaxed) && !BUS_ASLEEP.load(Ordering::Relaxed)
    }

    fn send(&mut self, frame: &Frame) -> bool {
        TO_COMPUTER.try_send(*frame).is_ok()
    }

    fn receive(&mut self) -> Option<Frame> {
        FROM_COMPUTER.try_receive().ok()
    }
}

struct BusWatcher;

impl Handler for BusWatcher {
    fn suspended(&mut self, suspended: bool) {
        BUS_ASLEEP.store(suspended, Ordering::Relaxed);
    }

    fn reset(&mut self) {
        BUS_ASLEEP.store(false, Ordering::Relaxed);
    }
}

/// Работает всё время, пока цикл управления не занимает процессор.
pub async fn run(
    otg: Peri<'static, peripherals::USB_OTG_FS>,
    dp: Peri<'static, peripherals::PA12>,
    dm: Peri<'static, peripherals::PA11>,
) -> ! {
    let mut received = [0; 256];
    let mut settings = usb::Config::default();
    settings.vbus_detection = false; // вывод PA9 на Black Pill к USB не подключён
    let driver = Driver::new_fs(otg, Interrupts, dp, dm, &mut received, settings);
    let mut about = embassy_usb::Config::new(0x0483, 0x5740);
    about.manufacturer = Some("TETC");
    about.product = Some("TETC bench F411");
    about.serial_number = Some("bench-0");
    about.max_power = 100;
    about.max_packet_size_0 = 64;
    let (mut description, mut bos, mut control) = ([0; 256], [0; 256], [0; 64]);
    let (mut state, mut watcher) = (State::new(), BusWatcher);
    let mut builder = Builder::new(driver, about, &mut description, &mut bos, &mut [], &mut control);
    let (mut sender, mut receiver, port) = CdcAcmClass::new(&mut builder, &mut state, 64).split_with_control();
    builder.handler(&mut watcher);
    let mut device = builder.build();

    let talk = async {
        loop {
            sender.wait_connection().await;
            until_port(&port, true).await;
            TO_COMPUTER.clear(); // кадры, которые остались от прежнего подключения
            PORT_OPEN.store(true, Ordering::Relaxed);
            select3(until_port(&port, false), send(&mut sender), receive(&mut receiver)).await;
            PORT_OPEN.store(false, Ordering::Relaxed);
        }
    };
    // процессор не засыпает между циклами: его ток остаётся ровным, а с ним и опорное напряжение АЦП. Предосторожность, не измерено
    let stay_awake = async {
        loop {
            yield_now().await;
        }
    };
    match join3(device.run(), talk, stay_awake).await {}
}

/// Дождаться, пока компьютер откроет порт или закроет его.
async fn until_port(port: &ControlChanged<'_>, open: bool) {
    while port.dtr() != open {
        port.control_changed().await;
    }
}

/// Передавать кадры, пока линия жива. Кадры собирают по нескольку: так передача занимает меньше пакетов.
async fn send<'d>(sender: &mut Sender<'d, Bus<'d>>) {
    let mut bytes = [0; 4 * WIRE_BYTES];
    loop {
        let mut frame = TO_COMPUTER.receive().await;
        let mut count = 0;
        loop {
            let mut wire = [0; WIRE_BYTES];
            let packed = frame.pack(&mut wire);
            bytes[count..count + packed.len()].copy_from_slice(packed);
            count += packed.len();
            if count + WIRE_BYTES > bytes.len() {
                break;
            }
            let Ok(next) = TO_COMPUTER.try_receive() else { break };
            frame = next;
        }
        // пакет короче наибольшего сам означает конец передачи, поэтому 63, а не 64
        for packet in bytes[..count].chunks(63) {
            if sender.write_packet(packet).await.is_err() {
                return;
            }
        }
    }
}

/// Принимать кадры, пока линия жива. Очередь команд полна: компьютер подождёт.
async fn receive<'d>(receiver: &mut Receiver<'d, Bus<'d>>) {
    let (mut packet, mut frames) = ([0; 64], FrameReceiver::new());
    while let Ok(count) = receiver.read_packet(&mut packet).await {
        for frame in packet[..count].iter().filter_map(|byte| frames.receive(*byte)) {
            FROM_COMPUTER.send(frame).await;
        }
    }
}
