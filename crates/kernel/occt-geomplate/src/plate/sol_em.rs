// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Plate_Plate::SolEm: derivatives of the fundamental solution of the Laplacian raised to a power, R^(m-1) * log(R) with
//! R = u*u + v*v. The polynomials are OCCT's, term by term and in its order.

/// What the derivatives at one point share. OCCT keeps the last point in Plate_Plate.
pub(super) struct SolEmPoint {
    u: f64,
    v: f64,
    r: f64,
    /// log(r)
    l: f64,
}

impl SolEmPoint {
    /// `u` and `v` are scaled already.
    pub fn new(u: f64, v: f64) -> SolEmPoint {
        // The sum is the same with u and v exchanged.
        let r = u * u + v * v;
        SolEmPoint { u, v, r, l: if r < 1.0e-20 { 0.0 } else { r.ln() } }
    }

    /// The derivative of order `iu` in u and `iv` in v, without the scale.
    pub fn derivative(&self, order: i32, iu: i32, iv: i32) -> f64 {
        if self.r < 1.0e-20 {
            return 0.0;
        }
        // The solution is symmetric in u and v.
        let (iu, iv, u, v) = if iv > iu { (iv, iu, self.v, self.u) } else { (iu, iv, self.u, self.v) };
        polynomial(order, iu, iv, u, v, self.r, self.l)
    }
}

/// `r` to an integer power by repeated multiplication.
fn power(r: f64, expo: i32) -> f64 {
    if expo == 0 {
        return 1.0;
    }
    let mut pr = r;
    for _ in 1..expo.abs() {
        pr *= r;
    }
    if expo < 0 {
        1. / pr
    } else {
        pr
    }
}

fn polynomial(order: i32, iu: i32, iv: i32, u: f64, v: f64, r: f64, l: f64) -> f64 {
    let m = f64::from(order);
    let mm1 = f64::from(order - 1);
    let u2 = u * u;
    let pr = power(r, order - 1 - iu - iv);
    match (iu, iv) {
        (0, 0) => {
            pr * l
        }
        (1, 0) => {
            2. * pr * u * (1. + l * mm1)
        }
        (1, 1) => {
            let m2 = m * m;
            4. * pr * u * v * ((2. * m - 3.) + (m2 - 3. * m + 2.) * l)
        }
        (2, 0) => {
            let m2 = m * m;
            2. * pr * (r - l * r + l * m * r - 6. * u2 + 4. * l * u2 + 4. * m * u2 - 6. * l * m * u2 + 2.
                * l * m2 * u2)
        }
        (2, 1) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let duv = -3. * r + 2. * l * r + 2. * m * r - 3. * l * m * r + l * m2 * r + 22. * u2 - 12. * l * u2 -
                24. * m * u2 + 22. * l * m * u2 + 6. * m2 * u2 - 12. * l * m2 * u2 + 2. * l * m3 * u2;
            duv * 4. * pr * v
        }
        (2, 2) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let v2 = v * v;
            let r2 = r * r;
            let duv = -3. * r2 + 2. * l * r2 + 2. * m * r2 - 3. * l * m * r2 + l * m2 * r2 + 22. * r * u2 - 12. * l
                * r * u2 - 24. * m * r * u2 + 22. * l * m * r * u2 + 6. * m2 * r * u2 - 12. * l * m2 * r * u2;
            let duv = duv + (2. * l * m3 * r * u2 + 22. * r * v2 - 12. * l * r * v2 - 24. * m * r * v2 + 22. * l * m
                * r * v2 + 6. * m2 * r * v2 - 12. * l * m2 * r * v2 + 2. * l * m3 * r * v2 - 200. * u2 * v2 + 96. *
                l * u2 * v2);
            let duv = duv + (280. * m * u2 * v2 - 200. * l * m * u2 * v2 - 120. * m2 * u2 * v2 + 140. * l * m2 * u2
                * v2 + 16. * m3 * u2 * v2 - 40. * l * m3 * u2 * v2 + 4. * l * m4 * u2 * v2);
            4. * pr * duv
        }
        (3, 0) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let duv = -9. * r + 6. * l * r + 6. * m * r - 9. * l * m * r + 3. * l * m2 * r + 22. * u2 - 12. * l * u2
                - 24. * m * u2 + 22. * l * m * u2 + 6. * m2 * u2 - 12. * l * m2 * u2 + 2. * l * m3 * u2;
            duv * 4. * pr * u
        }
        (3, 1) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let duv = 33. * r - 18. * l * r - 36. * m * r + 33. * l * m * r + 9. * m2 * r - 18. * l * m2 * r + 3. *
                l * m3 * r - 100. * u2 + 48. * l * u2 + 140. * m * u2 - 100. * l * m * u2 - 60. * m2 * u2 + 70. * l
                * m2 * u2;
            let duv = duv + (8. * m3 * u2 - 20. * l * m3 * u2 + 2. * l * m4 * u2);
            8. * pr * u * v * duv
        }
        (3, 2) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let m5 = m4 * m;
            let ru2 = r * u2;
            let v2 = v * v;
            let rv2 = r * v2;
            let u2v2 = v2 * u2;
            let r2 = r * r;
            let duv = -100. * ru2 + 48. * l * ru2 + 140. * m * ru2 - 100. * l * m * ru2 - 60. * m2 * ru2 + 70. * l *
                m2 * ru2 + 8. * m3 * ru2 - 20. * l * m3 * ru2 + 2. * l * m4 * ru2 - 300. * rv2 + 144. * l * rv2 +
                420. * m * rv2 - 300. * l * m * rv2 - 180. * m2 * rv2 + 210. * l * m2 * rv2 + 24. * m3 * rv2 - 60. *
                l * m3 * rv2 + 6. * l * m4 * rv2 + 33. * r2 - 18. * l * r2 - 36. * m * r2 + 33. * l * m * r2 + 9. *
                m2 * r2 - 18. * l * m2 * r2 + 3. * l * m3 * r2 + 1096. * u2v2 - 480. * l * u2v2 - 1800. * m * u2v2 +
                1096. * l * m * u2v2 + 1020. * m2 * u2v2 - 900. * l * m2 * u2v2 - 240. * m3 * u2v2 + 340. * l * m3 *
                u2v2 + 20. * m4 * u2v2 - 60. * l * m4 * u2v2 + 4. * l * m5 * u2v2;
            8. * pr * u * duv
        }
        (3, 3) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let m5 = m3 * m2;
            let m6 = m3 * m3;
            let ru2 = r * u2;
            let v2 = v * v;
            let rv2 = r * v2;
            let u2v2 = v2 * u2;
            let r2 = r * r;
            let duv = 1644. * ru2 - 720. * l * ru2 - 2700. * m * ru2 + 1644. * l * m * ru2 + 1530. * m2 * ru2 -
                1350. * l * m2 * ru2 - 360. * m3 * ru2 + 510. * l * m3 * ru2 + 30. * m4 * ru2 - 90. * l * m4 * ru2 +
                6. * l * m5 * ru2 + 1644. * rv2 - 720. * l * rv2 - 2700. * m * rv2 + 1644. * l * m * rv2 + 1530. *
                m2 * rv2 - 1350. * l * m2 * rv2 - 360. * m3 * rv2 + 510. * l * m3 * rv2 + 30. * m4 * rv2 - 90. * l *
                m4 * rv2 + 6. * l * m5 * rv2 - 450. * r2 + 216. * l * r2 + 630. * m * r2 - 450. * l * m * r2 - 270.
                * m2 * r2 + 315. * l * m2 * r2 + 36. * m3 * r2 - 90. * l * m3 * r2 + 9. * l * m4 * r2 - 7056. * u2v2
                + 2880. * l * u2v2 + 12992. * m * u2v2 - 7056. * l * m * u2v2 - 8820. * m2 * u2v2 + 6496. * l * m2 *
                u2v2 + 2800. * m3 * u2v2 - 2940. * l * m3 * u2v2 - 420. * m4 * u2v2 + 700. * l * m4 * u2v2 + 24. *
                m5 * u2v2 - 84. * l * m5 * u2v2 + 4. * l * m6 * u2v2;
            16. * pr * u * v * duv
        }
        (4, 0) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let u4 = u2 * u2;
            let r2 = r * r;
            let duv = -9. * r2 + 6. * l * r2 + 6. * m * r2 - 9. * l * m * r2 + 3. * l * m2 * r2 + 132. * r * u2 -
                72. * l * r * u2 - 144. * m * r * u2 + 132. * l * m * r * u2 + 36. * m2 * r * u2 - 72. * l * m2 * r
                * u2;
            let duv = duv + (12. * l * m3 * r * u2 - 200. * u4 + 96. * l * u4 + 280. * m * u4 - 200. * l * m * u4 -
                120. * m2 * u4 + 140. * l * m2 * u4 + 16. * m3 * u4 - 40. * l * m3 * u4 + 4. * l * m4 * u4);
            4. * pr * duv
        }
        (4, 1) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let m5 = m2 * m3;
            let u4 = u2 * u2;
            let ru2 = r * u2;
            let r2 = r * r;
            let duv = -600. * ru2 + 288. * l * ru2 + 840. * m * ru2 - 600. * l * m * ru2 - 360. * m2 * ru2 + 420. *
                l * m2 * ru2 + 48. * m3 * ru2 - 120. * l * m3 * ru2 + 12. * l * m4 * ru2 + 33. * r2 - 18. * l * r2 -
                36. * m * r2 + 33. * l * m * r2 + 9. * m2 * r2 - 18. * l * m2 * r2 + 3. * l * m3 * r2 + 1096. * u4 -
                480. * l * u4 - 1800. * m * u4 + 1096. * l * m * u4 + 1020. * m2 * u4 - 900. * l * m2 * u4 - 240. *
                m3 * u4 + 340. * l * m3 * u4 + 20. * m4 * u4 - 60. * l * m4 * u4 + 4. * l * m5 * u4;
            8. * pr * v * duv
        }
        (4, 2) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let m5 = m2 * m3;
            let m6 = m3 * m3;
            let u4 = u2 * u2;
            let r2 = r * r;
            let r3 = r2 * r;
            let v2 = v * v;
            let u2v2 = v2 * u2;
            let ru2v2 = r * u2v2;
            let u4v2 = u4 * v2;
            let r2u2 = r2 * u2;
            let ru4 = r * u4;
            let r2v2 = r2 * v2;
            let duv = 6576. * ru2v2 - 2880. * l * ru2v2 - 10800. * m * ru2v2 + 6576. * l * m * ru2v2 + 6120. * m2 *
                ru2v2 - 5400. * l * m2 * ru2v2 - 1440. * m3 * ru2v2 + 2040. * l * m3 * ru2v2 + 120. * m4 * ru2v2 -
                360. * l * m4 * ru2v2 + 24. * l * m5 * ru2v2 + 1096. * ru4 - 480. * l * ru4 - 1800. * m * ru4 +
                1096. * l * m * ru4 + 1020. * m2 * ru4 - 900. * l * m2 * ru4 - 240. * m3 * ru4 + 340. * l * m3 * ru4
                + 20. * m4 * ru4 - 60. * l * m4 * ru4 + 4. * l * m5 * ru4 - 600. * r2u2 + 288. * l * r2u2 + 840. * m
                * r2u2 - 600. * l * m * r2u2 - 360. * m2 * r2u2 + 420. * l * m2 * r2u2 + 48. * m3 * r2u2 - 120. * l
                * m3 * r2u2 + 12. * l * m4 * r2u2 - 300. * r2v2 + 144. * l * r2v2 + 420. * m * r2v2 - 300. * l * m *
                r2v2 - 180. * m2 * r2v2 + 210. * l * m2 * r2v2 + 24. * m3 * r2v2 - 60. * l * m3 * r2v2 + 6. * l * m4
                * r2v2 + 33. * r3 - 18. * l * r3 - 36. * m * r3 + 33. * l * m * r3 + 9. * m2 * r3 - 18. * l * m2 *
                r3 + 3. * l * m3 * r3 - 14112. * u4v2 + 5760. * l * u4v2 + 25984. * m * u4v2 - 14112. * l * m * u4v2
                - 17640. * m2 * u4v2 + 12992. * l * m2 * u4v2 + 5600. * m3 * u4v2 - 5880. * l * m3 * u4v2 - 840. *
                m4 * u4v2 + 1400. * l * m4 * u4v2 + 48. * m5 * u4v2 - 168. * l * m5 * u4v2 + 8. * l * m6 * u4v2;
            8. * pr * duv
        }
        (4, 3) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let m5 = m2 * m3;
            let m6 = m3 * m3;
            let m7 = m3 * m4;
            let u4 = u2 * u2;
            let r2 = r * r;
            let r3 = r2 * r;
            let v2 = v * v;
            let u2v2 = v2 * u2;
            let ru2v2 = r * u2v2;
            let u4v2 = u4 * v2;
            let r2u2 = r2 * u2;
            let r2v2 = r2 * v2;
            let ru4 = r * u4;
            let duv = -42336. * ru2v2 + 17280. * l * ru2v2 + 77952. * m * ru2v2 - 42336. * l * m * ru2v2 - 52920. *
                m2 * ru2v2 + 38976. * l * m2 * ru2v2 + 16800. * m3 * ru2v2 - 17640. * l * m3 * ru2v2 - 2520. * m4 *
                ru2v2 + 4200. * l * m4 * ru2v2 + 144. * m5 * ru2v2 - 504. * l * m5 * ru2v2 + 24. * l * m6 * ru2v2 -
                21168. * ru4 + 8640. * l * ru4 + 38976. * m * ru4 - 21168. * l * m * ru4 - 26460. * m2 * ru4 +
                19488. * l * m2 * ru4 + 8400. * m3 * ru4 - 8820. * l * m3 * ru4 - 1260. * m4 * ru4 + 2100. * l * m4
                * ru4 + 72. * m5 * ru4 - 252. * l * m5 * ru4 + 12. * l * m6 * ru4 + 9864. * r2u2 - 4320. * l * r2u2
                - 16200. * m * r2u2 + 9864. * l * m * r2u2 + 9180. * m2 * r2u2 - 8100. * l * m2 * r2u2 - 2160. * m3
                * r2u2 + 3060. * l * m3 * r2u2 + 180. * m4 * r2u2 - 540. * l * m4 * r2u2 + 36. * l * m5 * r2u2 +
                1644. * r2v2 - 720. * l * r2v2 - 2700. * m * r2v2 + 1644. * l * m * r2v2 + 1530. * m2 * r2v2 - 1350.
                * l * m2 * r2v2 - 360. * m3 * r2v2 + 510. * l * m3 * r2v2 + 30. * m4 * r2v2 - 90. * l * m4 * r2v2 +
                6. * l * m5 * r2v2 - 450. * r3 + 216. * l * r3 + 630. * m * r3 - 450. * l * m * r3 - 270. * m2 * r3
                + 315. * l * m2 * r3 + 36. * m3 * r3 - 90. * l * m3 * r3 + 9. * l * m4 * r3 + 104544. * u4v2 -
                40320. * l * u4v2 - 210112. * m * u4v2 + 104544. * l * m * u4v2 + 162456. * m2 * u4v2 - 105056. * l
                * m2 * u4v2 - 62720. * m3 * u4v2 + 54152. * l * m3 * u4v2 + 12880. * m4 * u4v2 - 15680. * l * m4 *
                u4v2 - 1344. * m5 * u4v2 + 2576. * l * m5 * u4v2 + 56. * m6 * u4v2 - 224. * l * m6 * u4v2 + 8. * l *
                m7 * u4v2;
            16. * pr * v * duv
        }
        (5, 0) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let m5 = m2 * m3;
            let u4 = u2 * u2;
            let r2 = r * r;
            let ru2 = r * u2;
            let duv = -1000. * ru2 + 480. * l * ru2 + 1400. * m * ru2 - 1000. * l * m * ru2 - 600. * m2 * ru2 + 700.
                * l * m2 * ru2 + 80. * m3 * ru2 - 200. * l * m3 * ru2 + 20. * l * m4 * ru2 + 165. * r2 - 90. * l *
                r2 - 180. * m * r2 + 165. * l * m * r2 + 45. * m2 * r2 - 90. * l * m2 * r2 + 15. * l * m3 * r2 +
                1096. * u4 - 480. * l * u4 - 1800. * m * u4 + 1096. * l * m * u4 + 1020. * m2 * u4 - 900. * l * m2 *
                u4 - 240. * m3 * u4 + 340. * l * m3 * u4 + 20. * m4 * u4 - 60. * l * m4 * u4 + 4. * l * m5 * u4;
            8. * pr * u * duv
        }
        (5, 1) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let m5 = m2 * m3;
            let m6 = m3 * m3;
            let u4 = u2 * u2;
            let ru2 = r * u2;
            let r2 = r * r;
            let duv = 5480. * ru2 - 2400. * l * ru2 - 9000. * m * ru2 + 5480. * l * m * ru2 + 5100. * m2 * ru2 -
                4500. * l * m2 * ru2 - 1200. * m3 * ru2 + 1700. * l * m3 * ru2 + 100. * m4 * ru2 - 300. * l * m4 *
                ru2 + 20. * l * m5 * ru2 - 750. * r2 + 360. * l * r2 + 1050. * m * r2 - 750. * l * m * r2 - 450. *
                m2 * r2 + 525. * l * m2 * r2 + 60. * m3 * r2 - 150. * l * m3 * r2 + 15. * l * m4 * r2 - 7056. * u4 +
                2880. * l * u4 + 12992. * m * u4 - 7056. * l * m * u4 - 8820. * m2 * u4 + 6496. * l * m2 * u4 +
                2800. * m3 * u4 - 2940. * l * m3 * u4 - 420. * m4 * u4 + 700. * l * m4 * u4 + 24. * m5 * u4 - 84. *
                l * m5 * u4 + 4. * l * m6 * u4;
            16. * pr * u * v * duv
        }
        (5, 2) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let m5 = m2 * m3;
            let m6 = m3 * m3;
            let m7 = m3 * m4;
            let u4 = u2 * u2;
            let r2 = r * r;
            let r3 = r2 * r;
            let v2 = v * v;
            let u2v2 = v2 * u2;
            let ru2v2 = r * u2v2;
            let u4v2 = u4 * v2;
            let r2u2 = r2 * u2;
            let r2v2 = r2 * v2;
            let ru4 = r * u4;
            let duv = -70560. * ru2v2 + 28800. * l * ru2v2 + 129920. * m * ru2v2 - 70560. * l * m * ru2v2 - 88200. *
                m2 * ru2v2 + 64960. * l * m2 * ru2v2 + 28000. * m3 * ru2v2 - 29400. * l * m3 * ru2v2 - 4200. * m4 *
                ru2v2 + 7000. * l * m4 * ru2v2 + 240. * m5 * ru2v2 - 840. * l * m5 * ru2v2 + 40. * l * m6 * ru2v2 -
                7056. * ru4 + 2880. * l * ru4 + 12992. * m * ru4 - 7056. * l * m * ru4 - 8820. * m2 * ru4 + 6496. *
                l * m2 * ru4 + 2800. * m3 * ru4 - 2940. * l * m3 * ru4 - 420. * m4 * ru4 + 700. * l * m4 * ru4 + 24.
                * m5 * ru4 - 84. * l * m5 * ru4 + 4. * l * m6 * ru4 + 5480. * r2u2 - 2400. * l * r2u2 - 9000. * m *
                r2u2 + 5480. * l * m * r2u2 + 5100. * m2 * r2u2 - 4500. * l * m2 * r2u2 - 1200. * m3 * r2u2 + 1700.
                * l * m3 * r2u2 + 100. * m4 * r2u2 - 300. * l * m4 * r2u2 + 20. * l * m5 * r2u2 + 8220. * r2v2 -
                3600. * l * r2v2 - 13500. * m * r2v2 + 8220. * l * m * r2v2 + 7650. * m2 * r2v2 - 6750. * l * m2 *
                r2v2 - 1800. * m3 * r2v2 + 2550. * l * m3 * r2v2 + 150. * m4 * r2v2 - 450. * l * m4 * r2v2 + 30. * l
                * m5 * r2v2 - 750. * r3 + 360. * l * r3 + 1050. * m * r3 - 750. * l * m * r3 - 450. * m2 * r3 + 525.
                * l * m2 * r3 + 60. * m3 * r3 - 150. * l * m3 * r3 + 15. * l * m4 * r3 + 104544. * u4v2 - 40320. * l
                * u4v2 - 210112. * m * u4v2 + 104544. * l * m * u4v2 + 162456. * m2 * u4v2 - 105056. * l * m2 * u4v2
                - 62720. * m3 * u4v2 + 54152. * l * m3 * u4v2 + 12880. * m4 * u4v2 - 15680. * l * m4 * u4v2 - 1344.
                * m5 * u4v2 + 2576. * l * m5 * u4v2 + 56. * m6 * u4v2 - 224. * l * m6 * u4v2 + 8. * l * m7 * u4v2;
            16. * pr * u * duv
        }
        (6, 0) => {
            let m2 = m * m;
            let m3 = m2 * m;
            let m4 = m2 * m2;
            let m5 = m2 * m3;
            let m6 = m3 * m3;
            let u4 = u2 * u2;
            let u6 = u2 * u4;
            let r2 = r * r;
            let r3 = r2 * r;
            let r2u2 = r2 * u2;
            let ru4 = r * u4;
            let duv = 16440. * ru4 - 7200. * l * ru4 - 27000. * m * ru4 + 16440. * l * m * ru4 + 15300. * m2 * ru4 -
                13500. * l * m2 * ru4 - 3600. * m3 * ru4 + 5100. * l * m3 * ru4 + 300. * m4 * ru4 - 900. * l * m4 *
                ru4 + 60. * l * m5 * ru4 - 4500. * r2u2 + 2160. * l * r2u2 + 6300. * m * r2u2 - 4500. * l * m * r2u2
                - 2700. * m2 * r2u2 + 3150. * l * m2 * r2u2 + 360. * m3 * r2u2 - 900. * l * m3 * r2u2 + 90. * l * m4
                * r2u2 + 165. * r3 - 90. * l * r3 - 180. * m * r3 + 165. * l * m * r3 + 45. * m2 * r3 - 90. * l * m2
                * r3 + 15. * l * m3 * r3 - 14112. * u6 + 5760. * l * u6 + 25984. * m * u6 - 14112. * l * m * u6 -
                17640. * m2 * u6 + 12992. * l * m2 * u6 + 5600. * m3 * u6 - 5880. * l * m3 * u6 - 840. * m4 * u6 +
                1400. * l * m4 * u6 + 48. * m5 * u6 - 168. * l * m5 * u6 + 8. * l * m6 * u6;
            8. * pr * duv
        }
        // Derivatives of a higher order do not come up.
        _ => 0.0,
    }
}
