pub use cu_bevy_terminal::CuBevyMonPanel;
use cu_bevy_terminal::{focus, split, terminal};
mod viewport;

use bevy::input::mouse::MouseWheel;
use bevy::input::{ButtonState, keyboard::KeyboardInput};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use cu_tuimon::{MonitorLogCapture, MonitorUi, MonitorUiAction, MonitorUiEvent, MonitorUiKey};
use cu29::context::CuContext;
use cu29::monitoring::{
    ComponentId, CopperListIoStats, CopperListView, CuComponentState, CuLoopTick, CuMonitor,
    CuMonitoringMetadata, CuMonitoringRuntime, Decision,
};
use cu29::{CuError, CuResult};

pub use cu_tuimon::{MonitorModel, MonitorScreen, MonitorUiOptions, ScrollDirection};
pub use focus::{CuBevyMonFocus, CuBevyMonFocusBorder, CuBevyMonSurface, CuBevyMonSurfaceNode};
pub use split::{
    CuBevyMonSplitLayoutConfig, CuBevyMonSplitLayoutEntities, CuBevyMonSplitMonitorPanel,
    CuBevyMonSplitRoot, CuBevyMonSplitSimPanel, CuBevyMonSplitStyle, spawn_split_layout,
};
pub use terminal::CuBevyMonFontOptions;
use terminal::CuBevyMonTerminal;
pub use viewport::CuBevyMonViewportSurface;

pub struct CuBevyMon {
    model: MonitorModel,
    log_capture: Option<std::sync::Mutex<MonitorLogCapture>>,
}

impl CuBevyMon {
    pub fn model(&self) -> MonitorModel {
        self.model.clone()
    }
}

impl CuMonitor for CuBevyMon {
    fn new(metadata: CuMonitoringMetadata, runtime: CuMonitoringRuntime) -> CuResult<Self> {
        Ok(Self {
            model: MonitorModel::from_metadata(&metadata).with_runtime(&runtime),
            log_capture: None,
        })
    }

    fn start(&mut self, ctx: &CuContext) -> CuResult<()> {
        self.model = self.model.clone().with_clock(ctx.clock.clone());
        self.log_capture = Some(std::sync::Mutex::new(MonitorLogCapture::to_model(
            self.model.clone(),
        )));
        Ok(())
    }

    fn process_copperlist(&self, ctx: &CuContext, view: CopperListView<'_>) -> CuResult<()> {
        if let Some(log_capture) = &self.log_capture {
            let mut log_capture = log_capture.lock().unwrap_or_else(|err| err.into_inner());
            log_capture.poll();
        }
        self.model.process_copperlist(ctx.cl_id(), view);
        Ok(())
    }

    fn observe_copperlist_io(&self, stats: CopperListIoStats) {
        self.model.observe_copperlist_io(stats);
    }

    fn observe_loop_tick(&self, _culistid: u64, tick: CuLoopTick) {
        self.model.observe_loop_tick(tick);
    }

    fn process_error(
        &self,
        component_id: ComponentId,
        step: CuComponentState,
        error: &CuError,
    ) -> Decision {
        self.model
            .set_component_error(component_id, error.to_string());
        match step {
            CuComponentState::Start => Decision::Shutdown,
            CuComponentState::Preprocess => Decision::Abort,
            CuComponentState::Process => Decision::Ignore,
            CuComponentState::Postprocess => Decision::Ignore,
            CuComponentState::Stop => Decision::Shutdown,
        }
    }

    fn stop(&mut self, _ctx: &CuContext) -> CuResult<()> {
        self.log_capture = None;
        self.model.reset_latency();
        Ok(())
    }
}

#[derive(Resource, Clone)]
pub struct CuBevyMonModel(pub MonitorModel);

#[derive(Resource)]
pub struct CuBevyMonUiState(pub MonitorUi);

#[derive(Resource, Clone)]
pub struct CuBevyMonTexture(pub Handle<Image>);

pub struct CuBevyMonPlugin {
    model: MonitorModel,
    options: MonitorUiOptions,
    font_options: CuBevyMonFontOptions,
    initial_focus: CuBevyMonSurface,
}

impl CuBevyMonPlugin {
    pub fn new(model: MonitorModel) -> Self {
        Self {
            model,
            options: MonitorUiOptions::default(),
            font_options: CuBevyMonFontOptions::default(),
            initial_focus: CuBevyMonSurface::Monitor,
        }
    }

    pub fn with_options(mut self, options: MonitorUiOptions) -> Self {
        self.options = options;
        self
    }

    pub fn with_initial_focus(mut self, initial_focus: CuBevyMonSurface) -> Self {
        self.initial_focus = initial_focus;
        self
    }

    pub fn with_font_options(mut self, font_options: CuBevyMonFontOptions) -> Self {
        self.font_options = font_options;
        self
    }

    pub fn with_font_size(mut self, size_px: u32) -> Self {
        self.font_options = CuBevyMonFontOptions::new(size_px);
        self
    }
}

impl Plugin for CuBevyMonPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(CuBevyMonModel(self.model.clone()))
            .insert_resource(CuBevyMonUiState(MonitorUi::new(
                self.model.clone(),
                self.options.clone(),
            )))
            .insert_resource(self.font_options.clone())
            .insert_resource(CuBevyMonFocus(self.initial_focus))
            .add_systems(Startup, setup_terminal_context)
            .add_systems(PostStartup, setup_terminal_texture)
            .add_systems(
                Update,
                (
                    focus::update_surface_focus_from_click,
                    handle_monitor_pointer_input.after(focus::update_surface_focus_from_click),
                    handle_monitor_scroll_input,
                    handle_monitor_keyboard_input,
                    focus::update_surface_focus_borders,
                    draw_bevymon,
                    render_terminal_to_handle.after(draw_bevymon),
                ),
            )
            .add_systems(
                PostUpdate,
                (
                    resize_terminal_to_panel,
                    viewport::sync_camera_viewports_to_surfaces,
                ),
            );
    }
}

fn setup_terminal_context(
    mut commands: Commands,
    font_options: Res<CuBevyMonFontOptions>,
) -> Result {
    commands.insert_resource(CuBevyMonTerminal::from_options(&font_options)?);
    Ok(())
}

fn setup_terminal_texture(
    mut commands: Commands,
    context: ResMut<CuBevyMonTerminal>,
    mut images: ResMut<Assets<Image>>,
) -> Result {
    let handle = images.add(context.image());
    commands.insert_resource(CuBevyMonTexture(handle));
    Ok(())
}

fn draw_bevymon(
    mut context: ResMut<CuBevyMonTerminal>,
    mut ui_state: ResMut<CuBevyMonUiState>,
) -> Result {
    context.draw(|frame| {
        ui_state.0.draw(frame);
    })?;
    Ok(())
}

fn render_terminal_to_handle(
    context: ResMut<CuBevyMonTerminal>,
    texture: Option<Res<CuBevyMonTexture>>,
    mut images: ResMut<Assets<Image>>,
) {
    let Some(texture) = texture else {
        return;
    };

    if let Some(mut image) = images.get_mut(&texture.0) {
        context.update_image(&mut image);
    }
}

fn handle_monitor_pointer_input(
    window: Single<&Window, With<PrimaryWindow>>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    context: Res<CuBevyMonTerminal>,
    mut ui_state: ResMut<CuBevyMonUiState>,
    panels: Query<(&ComputedNode, &bevy::ui::UiGlobalTransform), With<CuBevyMonPanel>>,
) {
    if !mouse_buttons.just_pressed(MouseButton::Left)
        && !mouse_buttons.just_released(MouseButton::Left)
    {
        return;
    }

    let Some((node, transform)) = panels.iter().next() else {
        return;
    };
    let Some((col, row)) = context.cell_at(&window, node, transform) else {
        return;
    };
    let event = if mouse_buttons.just_pressed(MouseButton::Left) {
        MonitorUiEvent::MouseDown { col, row }
    } else {
        MonitorUiEvent::MouseUp { col, row }
    };
    let _ = ui_state.0.handle_event(event);
}

fn handle_monitor_scroll_input(
    focus: Res<CuBevyMonFocus>,
    window: Single<&Window, With<PrimaryWindow>>,
    context: Res<CuBevyMonTerminal>,
    panels: Query<(&ComputedNode, &bevy::ui::UiGlobalTransform), With<CuBevyMonPanel>>,
    mut wheel_events: MessageReader<MouseWheel>,
    mut ui_state: ResMut<CuBevyMonUiState>,
) {
    if focus.0 != CuBevyMonSurface::Monitor {
        return;
    }
    let Some((node, transform)) = panels.iter().next() else {
        return;
    };
    let Some((col, row)) = context.cell_at(&window, node, transform) else {
        return;
    };
    for event in wheel_events.read() {
        for (amount, positive, negative, steps) in [
            (event.y, ScrollDirection::Up, ScrollDirection::Down, 1),
            (event.x, ScrollDirection::Right, ScrollDirection::Left, 5),
        ] {
            if amount != 0.0 {
                let direction = if amount > 0.0 { positive } else { negative };
                let _ = ui_state.0.handle_event(MonitorUiEvent::ScrollAt {
                    col,
                    row,
                    direction,
                    steps,
                });
            }
        }
    }
}

fn handle_monitor_keyboard_input(
    focus: Res<CuBevyMonFocus>,
    mut keyboard_inputs: MessageReader<KeyboardInput>,
    mut exit: MessageWriter<AppExit>,
    mut ui_state: ResMut<CuBevyMonUiState>,
) {
    if focus.0 != CuBevyMonSurface::Monitor {
        return;
    }

    for event in keyboard_inputs.read() {
        if event.state != ButtonState::Pressed {
            continue;
        }

        if let Some(key) = monitor_navigation_key(event.key_code) {
            dispatch_monitor_event(&mut ui_state.0, &mut exit, MonitorUiEvent::Key(key));
        }

        if let Some(text) = &event.text {
            for ch in text.chars().filter(|ch| !ch.is_control()) {
                dispatch_monitor_event(
                    &mut ui_state.0,
                    &mut exit,
                    MonitorUiEvent::Key(MonitorUiKey::Char(ch.to_ascii_lowercase())),
                );
            }
        }
    }
}

fn resize_terminal_to_panel(
    font: Res<CuBevyMonFontOptions>,
    mut context: ResMut<CuBevyMonTerminal>,
    panels: Query<&ComputedNode, With<CuBevyMonPanel>>,
) {
    let Some(panel) = panels.iter().next() else {
        return;
    };
    context.resize(panel.size(), UVec2::ONE, font.size_px);
}

fn dispatch_monitor_event(
    ui_state: &mut MonitorUi,
    exit: &mut MessageWriter<AppExit>,
    event: MonitorUiEvent,
) {
    match ui_state.handle_event(event) {
        MonitorUiAction::QuitRequested => {
            exit.write(AppExit::Success);
        }
        MonitorUiAction::None => {}
        MonitorUiAction::CopyLogSelection(_) => {}
    }
}

fn monitor_navigation_key(key_code: KeyCode) -> Option<MonitorUiKey> {
    match key_code {
        KeyCode::Enter => Some(MonitorUiKey::Enter),
        KeyCode::Backspace => Some(MonitorUiKey::Backspace),
        KeyCode::Tab => Some(MonitorUiKey::Tab),
        KeyCode::Escape => Some(MonitorUiKey::Esc),
        KeyCode::ArrowLeft => Some(MonitorUiKey::Left),
        KeyCode::ArrowRight => Some(MonitorUiKey::Right),
        KeyCode::ArrowUp => Some(MonitorUiKey::Up),
        KeyCode::ArrowDown => Some(MonitorUiKey::Down),
        _ => None,
    }
}
