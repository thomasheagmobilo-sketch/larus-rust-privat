fn main() {
    let sw_s = std::env::var("LARUS_SW").unwrap_or_else(|_| "/Volumes/Arbeit/bau/larus/larus-fixes/sw_sensor/sw_stm32".into());
    let sw = sw_s.as_str();
    println!("cargo:rerun-if-changed=cpp");
    let cmsis = std::env::var("CARGO_FEATURE_CMSIS").is_ok();
    let mut cpp = cc::Build::new();
    cpp.cpp(true)
        .compiler(std::env::var("LARUS_CXX").unwrap_or_else(|_| "/opt/homebrew/bin/g++-16".into()))
        .flag("-std=c++17").flag("-fno-strict-aliasing")
        .flag("-ffp-contract=off")
        .flag("-fno-fast-math").flag("-fno-builtin")
        .opt_level(2)
        .include(format!("{sw}/lib/Generic_Algorithms"))
        .warnings(false);
    if cmsis {
        // C++-Referenz mit den echten CMSIS-Funktionen aus Math_functions/ (unveraendert uebersetzt)
        cpp.include("cpp/cmsis_cpp_shim")
            .include("cpp/cmsis_c_shim")
            .include(format!("{sw}/Math_functions"))
            .include(format!("{sw}/lib/tests/stubs"))
            .file("cpp/ref.cpp")
            .file("cpp/filters_ref.cpp")
            .file("cpp/nav_ref.cpp")
            .file("cpp/nav2_ref.cpp")
            .file("cpp/replay_ref.cpp")
            .file("cpp/org_ref.cpp")
            .file(format!("{sw}/lib/NAV_Algorithms/organizer.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/earth_induction_model.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/sensor_orientation_setup.cpp"))
            .file("cpp/persist_ref.cpp")
            .file(format!("{sw}/lib/Output_Formatter/ascii_support.cpp"))
            .file(format!("{sw}/lib/Output_Formatter/NMEA_format.cpp"))
            .include(format!("{sw}/lib/NAV_Algorithms"))
            .include(format!("{sw}/lib/ARM_math"))
            .include(format!("{sw}/lib/Output_Formatter"))
            .file(format!("{sw}/lib/Persistent_Data/CRC16_table.cpp"))
            .file(format!("{sw}/lib/Persistent_Data/flexible_log_file.cpp"))
            .include(format!("{sw}/lib/Persistent_Data"))
            .include(format!("{sw}/lib/NAV_Algorithms"))
            .file(format!("{sw}/lib/NAV_Algorithms/atmosphere.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/air_density_observer.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/KalmanVario.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/KalmanVario_PVA.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/Kalman_V_A_observer.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/Kalman_V_A_Aoff_observer.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/variometer.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/AHRS.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/navigator.cpp"))
            .file(format!("{sw}/lib/NAV_Algorithms/compass_calibrator_3D.cpp"))
            .file("cpp/cmsis_direct.cpp")
            .file(format!("{sw}/Math_functions/my_asin.cpp"));
        cpp.compile("larus_ref");
        let mut c = cc::Build::new();
        c.compiler(std::env::var("LARUS_CC").unwrap_or_else(|_| "/opt/homebrew/bin/gcc-16".into()))
            .flag("-std=gnu11")
            .flag("-ffp-contract=off")
            .flag("-fno-fast-math").flag("-fno-builtin")
            .opt_level(2)
            .include("cpp/cmsis_c_shim")
            .include(format!("{sw}/Math_functions"))
            .include(format!("{sw}/lib/ARM_math"))
            .include(format!("{sw}/lib/tests/stubs"))
            .warnings(false);
        for f in ["arm_sin_f32", "arm_cos_f32", "arm_atan2_f32", "arm_common_tables", "arm_mat_trans_f32", "arm_mat_mult_f32", "arm_mat_inverse_f32"] {
            c.file(format!("{sw}/Math_functions/{f}.c"));
        }
        c.compile("cmsis_c");
    } else {
        cpp.include(format!("{sw}/lib/tests/stubs")).file("cpp/ref.cpp");
        cpp.compile("larus_ref");
    }
}
