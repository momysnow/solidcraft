//! The `heidenhain.cps` script suite (#926): the post binary on every recorded
//! edge-case stream (`recorded/streams/*.cnc`), its program or its named
//! refusal compared with the golden in `recorded/golden/heidenhain/`. No app, no
//! toolpath generation: the inputs are recorded, and their generators keep
//! them current (`recorded_streams.rs`, app's `recorded_post_streams.rs`).
//!
//! Regenerate after an intentional change, then read the diff:
//! `WRITE_GOLDEN=1 cargo test -p camcraft-post --test script_goldens script_heidenhain::`
//!
//! Gate map (M4.4): covers assets/posts/heidenhain.cps, camcraft_post::post::engine,
//! camcraft_post::post::cnc, the post binary.

use crate::recorded;

post_suite!("heidenhain.cps");

// #4085: the DIN/ISO post on the Fehlmann Picomax 55, whose installation
// states a manual tool change at the upper change position. The program
// halts at M06 there; a T block alone does not stop.
mod picomax {
    use super::recorded;
    use camcraft_post::{
        machine::parse_mch,
        post::{engine, machine},
    };
    use serde_json::Value;

    const STREAM: &str = include_str!("../klartext/contour.cnc");
    const MCH: &str = include_str!("../../../../assets/machines/fehlmann-picomax55.mch");

    fn picomax() -> Value {
        machine::mirror(&parse_mch(MCH).expect("the Picomax machine file"))
    }

    fn script(stem: &str) -> String {
        std::fs::read_to_string(recorded::repo().join("assets/posts").join(format!("{stem}.cps")))
            .expect("shipped post")
    }

    fn two_tools() -> String {
        let second = STREAM.replace("TOOL 2 FLAT-6", "TOOL 3 FLAT-6").replace("Arc contour", "Second contour");
        format!("{STREAM}{second}")
    }

    /// The block bodies without their N numbers.
    fn bodies(nc: &str) -> Vec<&str> {
        nc.lines()
            .filter_map(|l| l.strip_prefix('N').and_then(|l| l.split_once(' ')).map(|(_, b)| b.trim_end_matches('*')))
            .collect()
    }

    fn is_motion(b: &str) -> bool {
        ["G00", "G01", "G02", "G03"].iter().any(|g| b.split_whitespace().next() == Some(g))
    }

    #[test]
    fn din_iso_retracts_and_stops_before_the_second_tool_moves() {
        let out = engine::run(&script("heidenhain"), &picomax(), &two_tools()).expect("posts");
        assert!(out.warnings.is_empty(), "{:?}", out.warnings);
        recorded::compare("heidenhain.cps", "picomax_two_tools", "nc", &out.program);
        let b = bodies(&out.program);
        let t2 = b.iter().position(|l| l.starts_with("T2 G17")).expect("first tool call");
        let t3 = b.iter().position(|l| l.starts_with("T3 G17")).expect("second tool call");
        // The first change: the tool in the spindle is unknown, so a stop and no move.
        // M6, then M0: the halt does not depend on the M06 machine parameter (#4114).
        let first_m6 = b[..t2].iter().rposition(|l| *l == "M6").expect("M6 before the first tool");
        let first_stop = b[..t2].iter().rposition(|l| *l == "M0").expect("a stop before the first tool");
        assert!(first_m6 < first_stop, "{b:?}");
        assert!(!b[..t2].iter().any(|l| is_motion(l)), "no move before the first tool call: {b:?}");
        assert!(b[first_stop + 1..t2].iter().all(|l| l.starts_with(';')), "{b:?}");
        // The second change: spindle off, the M92 retract under the old tool call, the stop,
        // then the new tool call - and no move with the old tool after the stop.
        let between = &b[t2..t3];
        let off = between.iter().rposition(|l| *l == "M5").expect("spindle stops");
        let retract = between.iter().position(|l| *l == "G00 G90 Z+0 M92").expect("M92 retract");
        let m6 = between.iter().rposition(|l| *l == "M6").expect("M6");
        let stop = between.iter().rposition(|l| *l == "M0").expect("M0 stop");
        assert!(off < retract && retract < m6 && m6 < stop, "{between:?}");
        assert!(!between[retract + 1..].iter().any(|l| is_motion(l)), "{between:?}");
        assert!(between[stop + 1..].iter().all(|l| l.starts_with(';')), "{between:?}");
        assert_eq!(b.iter().filter(|l| **l == "M6").count(), 2, "{b:?}");
        assert_eq!(b.iter().filter(|l| **l == "M0").count(), 2, "{b:?}");
    }

    const VERIFIED: &str = "tooling.manual_change_verified";

    /// The Picomax file with `tooling.manual_change_verified` set to `flags`
    /// (`None` removes it) and the machine model set to `model`.
    fn installation(flags: Option<Value>, model: &str) -> Value {
        let mut file: Value = serde_json::from_str(MCH).expect("JSON");
        let tooling = file["tooling"].as_object_mut().expect("tooling");
        match flags {
            Some(v) => tooling.insert("manual_change_verified".into(), v),
            None => tooling.remove("manual_change_verified"),
        };
        file["general"]["model"] = model.into();
        machine::mirror(&parse_mch(&file.to_string()).expect("machine"))
    }

    /// #4114, #5258: the M92 retract and the stop are safe only where the
    /// machine file states both installation facts as true. A machine that
    /// states neither, or only one, is refused, and the refusal names each
    /// missing flag.
    #[test]
    fn din_iso_refuses_a_manual_change_machine_that_does_not_state_both_flags() {
        let both = [format!("{VERIFIED}.m92_is_change_position"), format!("{VERIFIED}.halts_on_m0")];
        let cases = [
            ("no field", None, vec![0, 1]),
            ("only M92", Some(serde_json::json!({"m92_is_change_position": true, "halts_on_m0": false})), vec![1]),
            ("only M0", Some(serde_json::json!({"m92_is_change_position": false, "halts_on_m0": true})), vec![0]),
        ];
        for (what, flags, missing) in cases {
            let other = installation(flags, "Fehlmann Picomax 55 (iTNC 530)");
            let why = engine::run(&script("heidenhain"), &other, &two_tools()).err().map(|e| e.to_string()).unwrap_or_default();
            assert!(why.contains("Heidenhain TNC: the manual-retract-top tool change"), "{what}: {why}");
            // #5258: an older project copy of the machine is told how to recover.
            assert!(why.contains("load the machine again from the machine library or its .mch file"), "{what}: {why}");
            for (i, flag) in both.iter().enumerate() {
                assert_eq!(why.contains(flag.as_str()), missing.contains(&i), "{what}: {flag}: {why}");
            }
        }
    }

    /// #5258: the fixed machine, model and NC check is gone. Another machine
    /// that states both flags posts the same program as the Picomax 55.
    #[test]
    fn din_iso_posts_any_machine_that_states_both_flags_as_the_picomax() {
        let flags = serde_json::json!({"m92_is_change_position": true, "halts_on_m0": true});
        let picomax_out = engine::run(&script("heidenhain"), &picomax(), &two_tools()).expect("Picomax posts");
        let other = installation(Some(flags), "Knee Mill (iTNC 530)");
        let out = engine::run(&script("heidenhain"), &other, &two_tools()).expect("a verified machine posts");
        assert!(out.warnings.is_empty(), "{:?}", out.warnings);
        // The program name is the machine model in file-name characters.
        let expected = picomax_out
            .program
            .replace("Fehlmann Picomax 55 (iTNC 530)", "Knee Mill (iTNC 530)")
            .replace("Fehlmann_Picomax_55__iTNC_530_", "Knee_Mill__iTNC_530_");
        assert_ne!(expected, picomax_out.program, "the model must appear in the program");
        assert_eq!(out.program, expected);
    }

    #[test]
    fn the_same_tool_again_is_no_change_and_writes_no_stop() {
        let again = STREAM.replace("Arc contour", "Second contour");
        let out = engine::run(&script("heidenhain"), &picomax(), &format!("{STREAM}{again}")).expect("posts");
        assert!(out.warnings.is_empty(), "{:?}", out.warnings);
        let b = bodies(&out.program);
        assert_eq!(b.iter().filter(|l| **l == "M6").count(), 1, "{b:?}");
        assert!(!b.contains(&"G00 G90 Z+0 M92"), "{b:?}");
    }

    #[test]
    fn an_automatic_change_writes_no_stop() {
        let mut file: Value = serde_json::from_str(MCH).expect("JSON");
        file["tooling"]["tool_change"] = "changer".into();
        let changer = machine::mirror(&parse_mch(&file.to_string()).expect("machine"));
        let out = engine::run(&script("heidenhain"), &changer, &two_tools()).expect("posts");
        let b = bodies(&out.program);
        assert!(!b.contains(&"M6") && !b.iter().any(|l| l.contains("M92")), "{b:?}");
    }

    /// The engine law, over every shipped post on the one shipped manual-change
    /// machine: only a post that declares the mode passes the law.
    #[test]
    fn every_shipped_post_without_the_manual_change_is_refused_on_the_picomax() {
        let dir = recorded::repo().join("assets/posts");
        let mut stems: Vec<String> = std::fs::read_dir(&dir)
            .expect("assets/posts")
            .filter_map(|e| e.ok()?.file_name().to_str()?.strip_suffix(".cps").map(str::to_owned))
            .collect();
        stems.sort();
        let handles = ["heidenhain", "heidenhain-klartext"];
        for stem in &stems {
            let result = engine::run(&script(stem), &picomax(), &two_tools());
            if handles.contains(&stem.as_str()) {
                let out = result.unwrap_or_else(|e| panic!("{stem}: {e}"));
                assert!(out.warnings.is_empty(), "{stem}: {:?}", out.warnings);
            } else {
                let why = result.err().map(|e| e.to_string()).unwrap_or_default();
                // #4290, #4548: richauto.cps and linuxcnc.cps declare the plain `manual` mode, not this machine's.
                let lacks = if stem == "richauto" || stem == "linuxcnc" {
                    "handles only the manual tool change modes manual"
                } else {
                    "does not declare manualToolChange"
                };
                assert!(
                    why.contains("the machine Fehlmann Picomax 55 (iTNC 530) changes tools by hand")
                        && why.contains(lacks),
                    "{stem}: {why}"
                );
            }
        }
        // A plain manual change states no change position: the DIN/ISO post is refused too.
        let mut file: Value = serde_json::from_str(MCH).expect("JSON");
        file["tooling"]["tool_change"] = "manual".into();
        let manual = machine::mirror(&parse_mch(&file.to_string()).expect("machine"));
        let why = engine::run(&script("heidenhain"), &manual, &two_tools()).err().map(|e| e.to_string()).unwrap_or_default();
        assert!(why.contains("the Heidenhain TNC post handles only the manual tool change modes manual-retract-top"), "{why}");
    }

    /// #4226: the G62 filter mode (P01) and the T range, by profile
    /// (docs/decisions/4226-g62-smoothing.md).
    mod g62 {
        use super::*;

        fn smoothed(tol: &str, mode: &str) -> String {
            STREAM.replace("PARAM Coolant off\n", &format!("PARAM Coolant off\nPARAM Smoothing {tol}\nPARAM SmoothingMode {mode}\n"))
        }

        /// The Picomax file with an edit; a stated control other than the
        /// Picomax's takes the automatic change (the manual change is verified
        /// for the Picomax control only).
        fn with(edit: impl Fn(&mut Value)) -> Value {
            let mut file: Value = serde_json::from_str(MCH).expect("JSON");
            edit(&mut file);
            machine::mirror(&parse_mch(&file.to_string()).expect("machine"))
        }

        fn control(model: &str, nc: &str) -> Value {
            with(|f| {
                f["tooling"]["tool_change"] = "changer".into();
                f["controller"]["identity"] = serde_json::json!({ "model": model, "nc_software": nc });
            })
        }

        fn g62_lines(m: &Value, tol: &str, mode: &str) -> (Vec<String>, Vec<String>) {
            let out = engine::run(&script("heidenhain"), m, &smoothed(tol, mode)).unwrap_or_else(|e| panic!("{tol} {mode}: {e}"));
            let lines = bodies(&out.program).into_iter().map(str::trim).filter(|b| b.starts_with("G62")).map(str::to_owned).collect();
            (lines, out.warnings)
        }

        fn refusal(m: &Value, tol: &str) -> String {
            engine::run(&script("heidenhain"), m, &smoothed(tol, "finish")).err().map(|e| e.to_string()).unwrap_or_default()
        }

        #[test]
        fn picomax_g62_stays_t_only_without_option_2() {
            let (lines, warnings) = g62_lines(&picomax(), "0.02", "finish");
            assert_eq!(lines, ["G62 T0.02", "G62"]);
            assert!(warnings.is_empty(), "{warnings:?}");
            let (lines, warnings) = g62_lines(&picomax(), "0.02", "rough");
            assert_eq!(lines, ["G62 T0.02", "G62"]);
            assert!(
                warnings.iter().any(|w| w.contains("smoothing mode rough is not written")
                    && w.contains("only with software option 2 (HSC machining)")),
                "{warnings:?}"
            );
        }

        /// #5417: NC 340 420 takes G62 P01 only with software option 2, as
        /// 34049x (User's Manual 360 994-23, front matter p. I and p. 359).
        #[test]
        fn itnc_340420_g62_mode_needs_option_2_as_34049x() {
            let ident = |nc: &str, opts: &[&str]| {
                with(|f| {
                    f["tooling"]["tool_change"] = "changer".into();
                    f["controller"]["identity"] =
                        serde_json::json!({ "model": "iTNC 530", "nc_software": nc, "installed_options": opts });
                })
            };
            // The G62 lines, and the notes on smoothing only (the profiles
            // differ in other notes, for example on cycle 247).
            let smooth = |(l, w): (Vec<String>, Vec<String>)| (l, w.into_iter().filter(|w| w.contains("smoothing")).collect::<Vec<_>>());
            let run = |m: &Value| (smooth(g62_lines(m, "0.02", "finish")), smooth(g62_lines(m, "0.1", "rough")));
            for (nc, opts, fin, rough) in [
                ("340420-05", &[][..], "G62 T0.02", "G62 T0.1"),
                ("340420-05", &["2"][..], "G62 T0.02 P01 0 P02 0", "G62 T0.1 P01 1 P02 0"),
            ] {
                let ((f, fw), (r, rw)) = run(&ident(nc, opts));
                assert_eq!(f, [fin, "G62"], "{nc} {opts:?}");
                assert_eq!(r, [rough, "G62"], "{nc} {opts:?}");
                // The same lines and the same notes as 340490 with the same options.
                let ((f9, fw9), (r9, rw9)) = run(&ident("340490-03", opts));
                let who = |w: &[String]| w.iter().map(|w| w.replace("340420-05 (profile itnc-340420)", "340490-03 (profile itnc-49x)")).collect::<Vec<_>>();
                assert_eq!((&f, &r, who(&fw), who(&rw)), (&f9, &r9, fw9, rw9), "{nc} {opts:?}");
                if opts.is_empty() {
                    assert!(fw.is_empty(), "{fw:?}");
                    assert!(
                        rw.iter().any(|w| w.contains("smoothing mode rough is not written: iTNC 530 NC 340420-05 (profile itnc-340420)")
                            && w.contains("only with software option 2 (HSC machining)")),
                        "{rw:?}"
                    );
                }
            }
        }

        /// #4095 step 3a: NC 340 422 takes G62 P01 only with software option 2
        /// (User's Manual 375 738-24, printed p6 and p451), as 34049x. The DIN/ISO
        /// post reads the same flag, so its 340422 output changes with it.
        #[test]
        fn itnc_340422_g62_mode_needs_option_2_as_34049x() {
            let ident = |nc: &str, opts: &[&str]| {
                with(|f| {
                    f["tooling"]["tool_change"] = "changer".into();
                    f["controller"]["identity"] =
                        serde_json::json!({ "model": "iTNC 530", "nc_software": nc, "installed_options": opts });
                })
            };
            let smooth = |(l, w): (Vec<String>, Vec<String>)| (l, w.into_iter().filter(|w| w.contains("smoothing")).collect::<Vec<_>>());
            let run = |m: &Value| (smooth(g62_lines(m, "0.02", "finish")), smooth(g62_lines(m, "0.1", "rough")));
            for (opts, fin, rough) in [
                (&[][..], "G62 T0.02", "G62 T0.1"),
                (&["2"][..], "G62 T0.02 P01 0 P02 0", "G62 T0.1 P01 1 P02 0"),
            ] {
                let ((f, fw), (r, rw)) = run(&ident("340422-01", opts));
                assert_eq!(f, [fin, "G62"], "{opts:?}");
                assert_eq!(r, [rough, "G62"], "{opts:?}");
                assert!(fw.is_empty(), "{fw:?}");
                if opts.is_empty() {
                    assert!(
                        rw.iter().any(|w| w.contains("smoothing mode rough is not written: iTNC 530 NC 340422-01 (profile itnc-340422)")
                            && w.contains("only with software option 2 (HSC machining)")),
                        "{rw:?}"
                    );
                } else {
                    assert!(rw.is_empty(), "{rw:?}");
                }
            }
        }

        #[test]
        fn g62_writes_the_finish_or_rough_mode_where_the_control_takes_it() {
            let opt2 = with(|f| f["controller"]["identity"]["installed_options"] = serde_json::json!(["2"]));
            let tnc640 = control("TNC 640", "340595-08");
            for m in [&opt2, &tnc640, &Value::Null] {
                let (fin, w) = g62_lines(m, "0.02", "finish");
                assert_eq!(fin, ["G62 T0.02 P01 0 P02 0", "G62"]);
                assert!(w.is_empty(), "{w:?}");
                let (rough, _) = g62_lines(m, "0.1", "rough");
                assert_eq!(rough, ["G62 T0.1 P01 1 P02 0", "G62"]);
            }
            // TNC 426/430: no documented P01 - T only, and a rough ask is told.
            let (rough, w) = g62_lines(&control("TNC 430", "280476-01"), "0.1", "rough");
            assert_eq!(rough, ["G62 T0.1", "G62"]);
            assert!(w.iter().any(|w| w.contains("has no documented G62 P01")), "{w:?}");
        }

        #[test]
        fn g62_refuses_a_t_outside_the_documented_range_by_name() {
            let tnc640_08 = control("TNC 640", "340595-08");
            assert_eq!(g62_lines(&tnc640_08, "10", "finish").0[0], "G62 T10 P01 0 P02 0");
            let why = refusal(&tnc640_08, "10.001");
            assert!(why.contains("smoothing tolerance T10.001 mm is above the largest T of TNC 640 NC 340595-08") && why.contains("(10 mm)"), "{why}");
            // 34059x-07 documents 0 to 99999.9999.
            assert_eq!(g62_lines(&control("TNC 640", "340595-07"), "12", "finish").0[0], "G62 T12 P01 0 P02 0");
            // The Picomax manual states no range: the narrowest documented one (10 mm).
            assert!(refusal(&picomax(), "12").contains("above the largest T of iTNC 530 NC 340490-03"));
            // A T that rounds to 0 is the builder's tolerance on the control.
            let why = refusal(&Value::Null, "0.0004");
            assert!(why.contains("writes T0 at 0.001 mm") && why.contains("refused, not posted"), "{why}");
            // TNC 410: no cycle 32.
            let why = refusal(&control("TNC 410", "286060-01"), "0.02");
            assert!(why.contains("has no tolerance cycle (cycle 32 / G62)"), "{why}");
        }
    }
}
