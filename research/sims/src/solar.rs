//! PVWatts chain (Dobos 2014) with textbook sun angles (Duffie and Beckman): sunlight in, daily energy out.
use crate::{places::*, Bugs, Model, Scale, Settings, K, V};

/// panel power and inverter limit are given as a share of the rated size
pub const SETTINGS: Settings = Settings {
    names: &["P0", "gamma", "Tn", "Pa"],
    untuned: [0.86, -0.0047, 45.0, 1.0 / 1.1, 0.0],
    low: [0.1, -0.02, 20.0, 0.1, 0.0],
    high: [10.0, 0.0, 100.0, 10.0, 0.0],
    scale: [Scale::Log, Scale::Plain(0.004), Scale::Plain(20.0), Scale::Log, Scale::Plain(1.0)],
};
/// below 2 degrees above the horizon there is no direct light, the same limit as in pvlib
const HORIZON: f64 = 0.03489949670250097; // cos(88 degrees)

/// one solar system in one year. Angles in radians, az from south with west positive
pub struct Year {
    pub name: String,
    pub lat: f64,
    /// degrees east
    pub lon: f64,
    pub tilt: f64,
    pub az: f64,
    /// rated size in W
    pub rated: f64,
    /// half-hours of the UTC year: sunlight on flat ground, sunlight from the sky, air temperature, wind
    pub ghi: Vec<f32>,
    pub dhi: Vec<f32>,
    pub air: Vec<f32>,
    pub wind: Vec<f32>,
    /// the scored day each half-hour belongs to by the sun, -1 for none, and the energy measured on each scored day (kWh)
    pub day: Vec<i32>,
    pub measured: Vec<f64>,
}

/// the half-hours with light on the panel, for one version
pub struct Solar {
    /// light on the panel, air temperature, wind, scored day
    light: Vec<(f64, f64, f64, u32)>,
    days: usize,
    rated: f64,
    bugs: Bugs,
    fine: bool,
}

impl Solar {
    #[allow(non_snake_case)]
    pub fn new(y: &Year, bugs: Bugs) -> Solar {
        let b = &bugs.0;
        let (lat, tilt, az) = (y.lat, y.tilt, y.az);
        let mut fine = true;
        let mut light = vec![];
        for (d, half_hours) in (0..y.ghi.len()).collect::<Vec<_>>().chunks(48).enumerate() {
            let n = (d + 1) as f64;
            let dec = P01(b[0], n);
            let Et = P02(b[1], n);
            fine &= (dec + Et).is_finite();
            for (h, &i) in half_hours.iter().enumerate() {
                if y.day[i] < 0 {
                    continue;
                }
                let (GHI, DHI, Ta, w) = (y.ghi[i] as f64, y.dhi[i] as f64, y.air[i] as f64, y.wind[i] as f64);
                let ha = P04(b[3], P03(b[2], Et, y.lon, h as f64 / 2.0));
                let cosz = P05(b[4], dec, ha, lat);
                let cosi = P06(b[5], az, dec, ha, lat, tilt);
                let Ib = if cosz < HORIZON { 0.0 } else { P07(b[6], DHI, GHI, cosz) };
                // no direct light on the back of the panel
                let (cosi, share) = if cosi <= 0.0 { (0.0, 0.0) } else { (cosi, P08(b[7], cosi).max(0.0)) };
                let G = P11(b[10], Ib, P09(b[8], DHI, tilt), P10(b[9], GHI, tilt), share, cosi);
                fine &= (ha + cosz + cosi + Ib + share + G).is_finite();
                if G != 0.0 {
                    light.push((G, Ta, w, y.day[i] as u32));
                } else {
                    // no light, no power, whatever the settings. The temperature still has to be a number
                    fine &= P12(b[11], G, Ta, V::splat(45.0), w).to_array()[0].is_finite();
                }
            }
        }
        Solar { light, days: y.measured.len(), rated: y.rated, bugs, fine }
    }
}

impl Model for Solar {
    fn len(&self) -> usize {
        self.days
    }

    #[allow(non_snake_case)]
    fn run(&self, x: &[V; K], out: &mut Vec<V>, _: &mut Vec<V>) -> V {
        let b = &self.bugs.0;
        let zero = V::splat(0.0);
        let [P0, gamma, Tn, Pa, _] = *x;
        let (P0, Pa) = (P0 * self.rated, Pa * self.rated);
        let mut check = V::splat(if self.fine { 0.0 } else { f64::NAN });
        out.clear();
        out.resize(self.days, zero);
        for &(G, Ta, w, day) in &self.light {
            let Tc = P12(b[11], G, Ta, Tn, w);
            let Pd = P13(b[12], G, P0, Tc, gamma);
            let on = Pd.simd_gt(zero);
            let eta = on.select(P14(b[13], Pa, Pd), zero);
            let Pg = on.select(P15(b[14], Pa, Pd, eta), zero).fast_max(zero);
            let dE = P16(b[15], Pg);
            check += (Tc + Pd + eta + Pg + dE) * 0.0;
            out[day as usize] += dE;
        }
        out.iter_mut().for_each(|e| *e = *e * 0.001);
        check
    }
}
