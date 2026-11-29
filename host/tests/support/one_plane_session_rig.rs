use std::f64::consts::TAU;
use std::fs;
use std::path::Path;

use vibro_receiver::balancing::session::{
    ControlIndex,
    Entry,
    Load,
    OnePlaneSession,
    OnePlaneSetup,
    RunRef,
    SavedHistory,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::{
    Selection,
    write_parquet,
};
use vibro_types::{
    AngleDeg,
    MassGrams,
};

use super::rig::{
    Mass,
    Rig,
    recording,
};

pub(super) const NAME: &str = "Ротор А";
pub(super) const FILE: &str = "balance-session--Ротор А.json";
const RIG: Rig = Rig {
    gain:       150.0,
    sensor_deg: 70.0,
    lag_deg:    35.0,
};
const UNBALANCE: Mass = Mass {
    grams:     4.0,
    angle_deg: 200.0,
};
const TRIAL: Mass = Mass {
    grams:     3.0,
    angle_deg: 60.0,
};
const INSTALLED: [Mass; 2] = [
    Mass {
        grams:     2.0,
        angle_deg: -10.0,
    },
    Mass {
        grams:     2.0,
        angle_deg: 50.0,
    },
];
// Два груза симметричны относительно 20°. Дополнительный дисбаланс в контрольном пуске даёт 12 LSB.
pub(super) const EXPECTED_AMPLITUDE: f64 = 80.38;
pub(super) const EXPECTED_PHASE: f64 = 314.0;
pub(super) const TRIM: f64 = 0.62;

fn load(mass: Mass) -> Load {
    Load {
        mass_g:    MassGrams::new(mass.grams),
        angle_deg: AngleDeg::new(mass.angle_deg),
    }
}

fn write_run(dir: &Path, name: &str, pga: u8, masses: &[Mass]) {
    let mut rec = recording(pga, name, 5, |psi| {
        let target = RIG.displacement(masses, psi);
        // Раннее выделение и ch0 содержат пригодный для анализа, но другой сигнал.
        let ch1 = if psi < 14.0 * TAU {
            200.0 * psi.sin()
        } else {
            target
        };
        [500.0 * psi.cos(), ch1]
    });
    rec.selection = Some(Selection {
        t_from: 0.04,
        t_to:   0.24,
    });
    write_parquet(&dir.join(name), &rec);
}

pub(super) fn replace_trial(dir: &Path) {
    let opposite = Mass {
        angle_deg: TRIAL.angle_deg + 180.0,
        ..TRIAL
    };
    write_run(dir, "011.parquet", 8, &[UNBALANCE, opposite]);
}

pub(super) fn write_session(dir: &Path, session: &OnePlaneSession) {
    fs::write(dir.join(FILE), serde_json::to_vec_pretty(session).unwrap()).unwrap();
}

pub(super) fn write_fixture(dir: &Path) -> OnePlaneSession {
    write_fixture_with_second_load(dir, None)
}

pub(super) fn write_fixture_with_second_load(dir: &Path, second_load: Option<Mass>) -> OnePlaneSession {
    let bias = Mass {
        grams: 0.08,
        ..UNBALANCE
    };
    let [first, second] = INSTALLED;
    write_run(dir, "010.parquet", 2, &[UNBALANCE]);
    write_run(dir, "011.parquet", 8, &[UNBALANCE, TRIAL]);
    write_run(dir, "012.parquet", 4, &[UNBALANCE, first, second, bias]);
    let mut second_masses = vec![UNBALANCE];
    if let Some(installed) = second_load {
        second_masses.extend([installed, bias]);
    }
    write_run(dir, "013.parquet", 1, &second_masses);

    let run_ref = |filename: &str, t_from, t_to| {
        RunRef {
            filename: filename.into(),
            window:   Selection { t_from, t_to },
        }
    };
    let setup = OnePlaneSetup {
        initial:    run_ref("010.parquet", 0.30, 0.56),
        with_trial: run_ref("011.parquet", 0.32, 0.54),
        control:    None,
        channel:    Channel::Ch1,
        trial:      load(TRIAL),
    };
    let calibration = setup
        .calibrate(None, |run| run.measure_parquet(dir, setup.channel))
        .unwrap();
    let session = OnePlaneSession {
        setup,
        influence: calibration.balance.influence.components(),
        history: SavedHistory {
            entries:  vec![
                Entry {
                    runs:      run_ref("012.parquet", 0.34, 0.56),
                    installed: [INSTALLED.map(load).to_vec()],
                },
                Entry {
                    runs:      run_ref("013.parquet", 0.36, 0.58),
                    installed: [second_load.map(load).into_iter().collect()],
                },
            ],
            selected: Some(ControlIndex(0)),
        },
    };
    write_session(dir, &session);
    session
}
