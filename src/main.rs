#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

mod gui;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() > 1 {
        #[cfg(windows)]
        attach_parent_console();
        let code = cansim::cli::run_cli(&args);
        std::process::exit(code);
    }
    if let Err(e) = gui::run_gui() {
        eprintln!("GUI failed: {e}");
        std::process::exit(1);
    }
}

#[cfg(windows)]
fn attach_parent_console() {
    // Best-effort: CLI output when launched from an existing console.
    #[link(name = "kernel32")]
    extern "system" {
        fn AttachConsole(dw_process_id: u32) -> i32;
    }
    const ATTACH_PARENT_PROCESS: u32 = 0xFFFFFFFF;
    unsafe {
        AttachConsole(ATTACH_PARENT_PROCESS);
    }
}
