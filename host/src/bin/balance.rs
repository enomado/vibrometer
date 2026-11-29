/// CLI одноплоскостной балансировки по двум записям виброметра.
///
/// Вектор 1× каждого пуска считается по выделению, сохранённому в записи
/// приёмником, а без выделения — по всей записи. Угол пробного и корректирующего
/// грузов отсчитывается от метки оборота против направления вращения.
use std::path::{
    Path,
    PathBuf,
};

use clap::{
    Parser,
    ValueEnum,
};
use vibro_analysis::balance::influence::TrialWeight;
use vibro_receiver::balancing::{
    RunMeasurement,
    balance_1plane,
    measure_run,
    whole_recording,
};
use vibro_receiver::order_tracking::Channel;
use vibro_receiver::recording_file::load_recording;
use vibro_types::AngleDeg;

#[derive(Clone, Copy, ValueEnum)]
enum ChannelArg {
    Ch0,
    Ch1,
}

#[derive(Parser)]
#[command(
    name = "balance",
    about = "Груз для одной плоскости по начальному и пробному пускам. Углы — от метки против вращения."
)]
struct Cli {
    /// Номер записи начального пуска (например, 12 → 012.parquet).
    initial: u32,

    /// Номер записи пуска с пробным грузом.
    with_trial: u32,

    /// Масса пробного груза, г.
    #[arg(long)]
    trial_mass: f64,

    /// Угол пробного груза от метки против вращения, градусы.
    #[arg(long)]
    trial_angle: f64,

    /// Канал АЦП.
    #[arg(long, value_enum, default_value_t = ChannelArg::Ch0)]
    channel: ChannelArg,

    /// Директория с записями.
    #[arg(long, default_value = "recordings")]
    dir: PathBuf,
}

fn measure(dir: &Path, num: u32, channel: Channel) -> anyhow::Result<RunMeasurement> {
    let path = dir.join(format!("{num:03}.parquet"));
    anyhow::ensure!(path.exists(), "нет файла {}", path.display());
    let rec = load_recording(&path, None);
    anyhow::ensure!(!rec.samples.is_empty(), "в {} нет сэмплов", path.display());
    let window = rec.selection.clone().unwrap_or_else(|| whole_recording(&rec));
    let run = measure_run(&rec, &window, channel)?;
    println!(
        "{num:03}: окно {:.2}–{:.2} с, {} обор., {:.1} об/мин, 1× {:.1} LSB @ {:.1}°",
        window.t_from,
        window.t_to,
        run.revolutions,
        run.rpm.as_f64(),
        run.vector.amplitude,
        run.vector.phase_deg().rem_euclid(360.0),
    );
    Ok(run)
}

fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    anyhow::ensure!(cli.trial_mass > 0.0, "масса пробного груза должна быть > 0");
    let channel = match cli.channel {
        ChannelArg::Ch0 => Channel::Ch0,
        ChannelArg::Ch1 => Channel::Ch1,
    };

    let initial = measure(&cli.dir, cli.initial, channel)?;
    let with_trial = measure(&cli.dir, cli.with_trial, channel)?;
    let trial = TrialWeight::new(cli.trial_mass, AngleDeg::new(cli.trial_angle).to_radians());
    let result = balance_1plane(&initial, &with_trial, trial)?;

    println!(
        "Отклик на пробный груз: {:.0} % начальной вибрации — {}",
        result.trial_ratio * 100.0,
        result.trial_quality
    );
    if result.rpm_change.abs() > 0.01 {
        println!(
            "ВНИМАНИЕ: обороты пусков различаются на {:.1} %, коэффициент влияния неточен",
            result.rpm_change * 100.0
        );
    }
    println!(
        "Корректирующий груз: {} (пробный груз снять, угол от метки против вращения)",
        result.correction
    );
    Ok(())
}
