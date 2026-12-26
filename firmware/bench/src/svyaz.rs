//! USB: слова человеку и кадры записи компьютеру наружу, команды внутрь. Писатель один, поэтому кадры с текстом не путаются. Нет
//! компьютера, всё уходит в никуда, и стенд этого не замечает: такт никогда никого не ждёт.

use crate::pult::Komanda;
use core::cell::Cell;
use embassy_futures::select::{Either, select};
use embassy_stm32::peripherals::USB_OTG_FS;
use embassy_stm32::usb::Driver;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::pipe::Pipe;
use embassy_usb::class::cdc_acm::{Receiver, Sender};
use heapless::String;
use tetc_core::zapis::{KADR_MAX, Kadr};

type Usb<'d> = Driver<'d, USB_OTG_FS>;

pub struct Svyaz {
    /// Очередь кадров: запас 128 мс.
    kadry: Channel<NoopRawMutex, Kadr, 128>,
    slova: Pipe<NoopRawMutex, 1024>,
    komanda: Cell<Option<Komanda>>,
    klavisha: Cell<bool>,
}

impl Svyaz {
    pub const fn new() -> Self {
        Svyaz { kadry: Channel::new(), slova: Pipe::new(), komanda: Cell::new(None), klavisha: Cell::new(false) }
    }

    /// Кадр в очередь, без ожидания. -> влез ли.
    pub fn kadr(&self, k: Kadr) -> bool {
        self.kadry.try_send(k).is_ok()
    }

    /// Слова человеку. Может подождать, поэтому только между прогонами.
    pub async fn skazat(&self, s: &str) {
        self.slova.write_all(s.as_bytes()).await;
    }

    pub fn komanda(&self) -> Option<Komanda> {
        self.komanda.take()
    }

    /// Человек нажал любую клавишу: в прогоне это «стоп», и недослушанная команда отменяется вместе с ним.
    pub fn klavisha(&self) -> bool {
        let k = self.klavisha.take();
        if k {
            self.komanda.set(None);
        }
        k
    }

    pub async fn raznosit<'d>(&self, mut tx: Sender<'d, Usb<'d>>, mut rx: Receiver<'d, Usb<'d>>) {
        loop {
            let v_nikuda = async {
                let mut t = [0u8; 63];
                loop {
                    select(self.kadry.receive(), self.slova.read(&mut t)).await;
                }
            };
            select(tx.wait_connection(), v_nikuda).await;
            self.kadry.clear();
            self.slova.clear();
            self.komanda.set(Some(Komanda::Pomosch));
            select(self.slushat(&mut rx), self.pisat(&mut tx)).await;
        }
    }

    async fn slushat<'d>(&self, rx: &mut Receiver<'d, Usb<'d>>) {
        let mut buf = [0u8; 64];
        let mut stroka: String<32> = String::new();
        while let Ok(n) = rx.read_packet(&mut buf).await {
            for &b in buf.iter().take(n) {
                self.klavisha.set(true);
                let eho: &[u8] = match b {
                    b'\r' | b'\n' => {
                        if !stroka.is_empty() {
                            self.komanda.set(Some(Komanda::razobrat(stroka.trim())));
                            stroka.clear();
                        }
                        b"\r\n"
                    }
                    // x: сразу, без Enter
                    b'x' if stroka.is_empty() => {
                        self.komanda.set(Some(Komanda::Stop));
                        b"x\r\n"
                    }
                    0x08 | 0x7f if stroka.pop().is_some() => b"\x08 \x08",
                    0x20..=0x7e if stroka.push(b as char).is_ok() => &[b],
                    _ => b"",
                };
                let _ = self.slova.try_write(eho);
            }
        }
    }

    /// Кадры вперёд, слова между ними. Ошибка записи: связь пропала, ждём новую.
    async fn pisat<'d>(&self, tx: &mut Sender<'d, Usb<'d>>) {
        let mut kadry = [0u8; 4 * KADR_MAX];
        let mut slova = [0u8; 63];
        loop {
            let chto = match select(self.kadry.receive(), self.slova.read(&mut slova)).await {
                Either::First(k) => {
                    let mut n = k.na_provod(&mut kadry);
                    while n + KADR_MAX <= kadry.len() {
                        let Ok(k) = self.kadry.try_receive() else { break };
                        n += kadry.get_mut(n..).map_or(0, |b| k.na_provod(b));
                    }
                    kadry.get(..n)
                }
                Either::Second(n) => slova.get(..n),
            };
            for paket in chto.unwrap_or(&[]).chunks(63) {
                if tx.write_packet(paket).await.is_err() {
                    return;
                }
            }
        }
    }
}
