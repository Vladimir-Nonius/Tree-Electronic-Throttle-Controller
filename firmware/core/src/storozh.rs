//! Сторож: причины не верить тому, что происходит. Ответ сейчас один на всё: мост выключить, пружина закроет.

/// Отказ. Защёлкивается до нового прогона.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Otkaz {
    /// Код датчика заслонки вне окна: обрыв или замыкание.
    Obryv,
    /// Дорожки датчика заслонки разошлись.
    Raznoboy,
    /// Дорожки ручки не согласны.
    Ruchka,
    /// Заслонка открыта больше, чем просили.
    Ubegaet,
    /// Заслонка не доезжает.
    Zastryala,
    /// Заслонка качается вокруг пути.
    Kachaet,
    /// Паспорт негодный: мост не включаем вовсе.
    Pasport,
    /// Калибровка не вышла; почему, спросить у неё.
    Kalibrovka,
    /// Счёт дал не число.
    NeChislo,
}

impl Otkaz {
    /// Имя для записей: такие же стоят во всех старых.
    pub fn name(self) -> &'static str {
        match self {
            Otkaz::Obryv => "SensorRange",
            Otkaz::Raznoboy => "SensorMismatch",
            Otkaz::Ruchka => "ручка: APS1/APS2 не согласны",
            Otkaz::Ubegaet => "RunAway",
            Otkaz::Zastryala => "Stuck",
            Otkaz::Kachaet => "Kachaet",
            Otkaz::Pasport => "Passport",
            Otkaz::Kalibrovka => "калибровка не вышла",
            Otkaz::NeChislo => "NeChislo",
        }
    }
}

/// Убегает: выше пути на столько, % хода, дольше стольких мс. Застряла: ниже пути.
const UBEG: (f32, u16) = (5.0, 200);
const ZASTR: (f32, u16) = (5.0, 500);

/// Качается: ошибка развернулась на столько, % хода, и столько разворотов за окно, мс. Качка связи это 20–28 Гц, двадцать
/// разворотов и больше.
const KACH: f32 = 0.4;
const KACH_N: u8 = 14;
const KACH_OKNO: u16 = 512;
/// Ошибку берём средней за столько мс: иначе считали бы шум датчика.
const KACH_SR: u16 = 8;

#[derive(Clone, Copy, Debug, Default)]
pub struct Storozh {
    ubeg_t: u16,
    zastr_t: u16,
    /// Сумма ошибки и число тактов в ней; крайняя точка нынешнего размаха и его сторона; разворотов; мс в окне.
    sum: f32,
    n: u16,
    kray: f32,
    vverh: bool,
    razv: u8,
    t: u16,
}

impl Storozh {
    /// Где просили быть и где заслонка, % хода.
    pub fn takt(&mut self, put: f32, mesto: f32) -> Option<Otkaz> {
        self.ubeg_t = if mesto - put > UBEG.0 { self.ubeg_t.saturating_add(1) } else { 0 };
        self.zastr_t = if put - mesto > ZASTR.0 { self.zastr_t.saturating_add(1) } else { 0 };
        if self.ubeg_t > UBEG.1 {
            return Some(Otkaz::Ubegaet);
        }
        if self.zastr_t > ZASTR.1 {
            return Some(Otkaz::Zastryala);
        }
        self.sum += put - mesto;
        self.n += 1;
        if self.n >= KACH_SR {
            let e = self.sum / f32::from(KACH_SR);
            (self.sum, self.n) = (0.0, 0);
            let nazad = if self.vverh { self.kray - e } else { e - self.kray };
            if nazad > KACH {
                (self.vverh, self.kray) = (!self.vverh, e);
                self.razv = self.razv.saturating_add(1);
            } else if nazad < 0.0 {
                self.kray = e;
            }
            if self.razv >= KACH_N {
                return Some(Otkaz::Kachaet);
            }
            self.t += KACH_SR;
            if self.t >= KACH_OKNO {
                (self.t, self.razv) = (0, 0);
            }
        }
        None
    }
}
