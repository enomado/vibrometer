use std::fs;
use std::io::ErrorKind;
use std::path::Path;

use eframe::egui;
use serde::Serialize;
use vibro_receiver::balancing::session::{
    Mode,
    SessionFile,
    SessionName,
};

use super::{
    COPY_RESULT_LABEL,
    EXPORT_RESULT_LABEL,
};

fn files(mode: Mode, dir: &Path) -> std::io::Result<Vec<SessionFile>> {
    let entries = match fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(error) if error.kind() == ErrorKind::NotFound => return Ok(Vec::new()),
        Err(error) => return Err(error),
    };
    let legacy = SessionFile::Legacy.filename(mode);
    let prefix = format!("{}--", mode.stem());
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

pub(super) enum Action {
    Save(SessionName),
    Open(SessionFile),
}

#[derive(Default)]
pub(super) struct Picker {
    name:              String,
    active:            Option<SessionFile>,
    calibration_saved: bool,
}

impl Picker {
    pub(super) fn calibration_changed(&mut self) {
        // Открытый файл остаётся доступен для обновления после нового расчёта.
        self.calibration_saved = false;
    }

    pub(super) fn calibration_source(&self, mode: Mode) -> String {
        if self.calibration_saved {
            let file = self
                .active
                .as_ref()
                .expect("сохранённая калибровка имеет файл сеанса");
            file.calibration_source(mode)
        } else {
            "Источник калибровки · расчёт по текущим назначениям пусков".into()
        }
    }

    pub(super) fn result_buttons(
        &self,
        ui: &mut egui::Ui,
        dir: &Path,
        mode: Mode,
        operator_text: impl Fn() -> String,
    ) -> egui::InnerResponse<Option<Result<String, String>>> {
        let copy = ui.button(COPY_RESULT_LABEL);
        if copy.clicked() {
            ui.ctx().copy_text(operator_text());
        }
        let file = match &self.active {
            Some(file @ SessionFile::Named(_)) if self.calibration_saved => Some(file),
            _ => None,
        };
        let export = ui
            .add_enabled(file.is_some(), egui::Button::new(EXPORT_RESULT_LABEL))
            .on_disabled_hover_text("Сохраните рассчитанный сеанс под именем");
        let status = if let Some(file) = file
            && export.clicked()
        {
            Some(
                file.write_operator_report(dir, mode, &operator_text())
                    .map(|path| format!("Результат выгружен · {}", path.display()))
                    .map_err(|error| format!("Не удалось выгрузить результат: {error:#}")),
            )
        } else {
            None
        };
        egui::InnerResponse::new(status, copy)
    }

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
            match files(mode, dir) {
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
            SessionFile::Named(name) => name.as_str().into(),
            SessionFile::Legacy => String::new(),
        };
        self.active = Some(file);
        self.calibration_saved = true;
        Ok(message)
    }
}
