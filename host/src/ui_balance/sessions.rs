use std::fs;
use std::io::ErrorKind;
use std::path::Path;

use anyhow::{
    Context as _,
    ensure,
};
use eframe::egui;
use serde::Serialize;
use serde::de::DeserializeOwned;

#[derive(Clone, Copy)]
pub(super) enum Mode {
    OnePlane,
    TwoPlanes,
}

impl Mode {
    fn stem(self) -> &'static str {
        match self {
            Self::OnePlane => "balance-session",
            Self::TwoPlanes => "balance-2planes-session",
        }
    }

    fn files(self, dir: &Path) -> std::io::Result<Vec<SessionFile>> {
        let entries = match fs::read_dir(dir) {
            Ok(entries) => entries,
            Err(error) if error.kind() == ErrorKind::NotFound => return Ok(Vec::new()),
            Err(error) => return Err(error),
        };
        let legacy = SessionFile::Legacy.filename(self);
        let prefix = format!("{}--", self.stem());
        let mut files = Vec::new();
        for entry in entries {
            let entry = entry?;
            let filename = entry.file_name();
            let Some(filename) = filename.to_str() else {
                continue;
            };
            if filename == legacy && entry.path().is_file() {
                files.push(SessionFile::Legacy);
            } else if let Some(name) = filename
                .strip_prefix(&prefix)
                .and_then(|name| name.strip_suffix(".json"))
                && let Ok(name) = SessionName::parse(name)
                && entry.file_type()?.is_file()
            {
                files.push(SessionFile::Named(name));
            }
        }
        files.sort();
        Ok(files)
    }
}

#[derive(Clone, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct SessionName(String);

impl SessionName {
    fn parse(name: &str) -> anyhow::Result<Self> {
        ensure!(!name.is_empty(), "Введите имя сеанса");
        ensure!(name.len() <= 180, "Имя сеанса слишком длинное");
        ensure!(
            name == name.trim()
                && !name
                    .chars()
                    .any(|ch| ch.is_control() || r#"\/:*?"<>|"#.contains(ch)),
            "Имя сеанса содержит недопустимый символ"
        );
        Ok(Self(name.into()))
    }
}

#[derive(Clone, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum SessionFile {
    Named(SessionName),
    Legacy,
}

impl SessionFile {
    fn filename(&self, mode: Mode) -> String {
        let stem = mode.stem();
        match self {
            Self::Named(name) => format!("{stem}--{}.json", name.0),
            Self::Legacy => format!("{stem}.json"),
        }
    }

    fn label(&self, mode: Mode) -> String {
        match self {
            Self::Named(name) => name.0.clone(),
            Self::Legacy => format!("Прежний JSON ({})", self.filename(mode)),
        }
    }

    pub(super) fn read<T: DeserializeOwned>(&self, dir: &Path, mode: Mode) -> anyhow::Result<T> {
        let path = dir.join(self.filename(mode));
        let json = fs::read(&path).with_context(|| format!("не удалось открыть {}", path.display()))?;
        serde_json::from_slice(&json).context("не удалось прочитать JSON сеанса")
    }
}

pub(super) enum Action {
    Save(SessionName),
    Open(SessionFile),
}

#[derive(Default)]
pub(super) struct Picker {
    name:   String,
    active: Option<SessionFile>,
}

impl Picker {
    pub(super) fn ui(&mut self, ui: &mut egui::Ui, dir: &Path, mode: Mode, can_save: bool) -> Option<Action> {
        ui.add(
            egui::TextEdit::singleline(&mut self.name)
                .desired_width(160.0)
                .hint_text("Имя сеанса"),
        );
        let target = SessionName::parse(self.name.trim());
        let update = target.as_ref().is_ok_and(|name| self.is_active(name));
        let button = egui::Button::new(if update {
            "Обновить сеанс"
        } else {
            "Сохранить сеанс"
        });
        let save = match &target {
            Ok(_) => {
                ui.add_enabled(can_save, button)
                    .on_disabled_hover_text("Сначала рассчитайте коррекцию")
            }
            Err(error) => {
                ui.add_enabled(false, button)
                    .on_disabled_hover_text(error.to_string())
            }
        };
        if save.clicked() {
            return target.ok().map(Action::Save);
        }
        ui.menu_button("Открыть сеанс", |ui| {
            let mut selected = None;
            match mode.files(dir) {
                Ok(files) if files.is_empty() => {
                    ui.label("Нет сохранённых сеансов");
                }
                Ok(files) => {
                    egui::ScrollArea::vertical().max_height(250.0).show(ui, |ui| {
                        for file in files {
                            let active = self.active.as_ref() == Some(&file);
                            if ui.selectable_label(active, file.label(mode)).clicked() {
                                selected = Some(Action::Open(file));
                                ui.close();
                            }
                        }
                    });
                }
                Err(error) => {
                    ui.label(format!("Не удалось прочитать список сеансов: {error}"));
                }
            }
            selected
        })
        .inner
        .flatten()
    }

    fn is_active(&self, name: &SessionName) -> bool {
        matches!(&self.active, Some(SessionFile::Named(active)) if active == name)
    }

    pub(super) fn write(
        &self,
        dir: &Path,
        mode: Mode,
        name: &SessionName,
        session: &impl Serialize,
    ) -> anyhow::Result<()> {
        let path = dir.join(SessionFile::Named(name.clone()).filename(mode));
        // Сначала записываем JSON целиком. Новый сеанс не должен перезаписать одноимённый.
        let mut temp = tempfile::NamedTempFile::new_in(dir)?;
        serde_json::to_writer_pretty(temp.as_file_mut(), session)?;
        temp.as_file().sync_all()?;
        if self.is_active(name) {
            temp.persist(&path)?;
        } else {
            temp.persist_noclobber(&path).map_err(|error| {
                if error.error.kind() == ErrorKind::AlreadyExists {
                    anyhow::anyhow!(
                        "Сеанс с таким именем уже есть. Откройте его для обновления или введите другое имя."
                    )
                } else {
                    error.into()
                }
            })?;
        }
        Ok(())
    }

    pub(super) fn finish(
        &mut self,
        mode: Mode,
        action: Action,
        result: anyhow::Result<()>,
    ) -> Result<String, String> {
        let (file, success, failure) = match action {
            Action::Save(name) => {
                (
                    SessionFile::Named(name),
                    "Сеанс сохранён",
                    "Не удалось сохранить сеанс",
                )
            }
            Action::Open(file) => (file, "Сеанс загружен", "Не удалось открыть сеанс"),
        };
        result.map_err(|error| format!("{failure}: {error:#}"))?;
        let message = format!("{success} · {}", file.label(mode));
        self.name = match &file {
            SessionFile::Named(name) => name.0.clone(),
            SessionFile::Legacy => String::new(),
        };
        self.active = Some(file);
        Ok(message)
    }
}
