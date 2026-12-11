#[cfg(all(test, feature = "std"))]
mod tests {
    use cu29_runtime::config::{ConnectionDelivery, CuConfig, read_configuration};
    use cu29_runtime::planner::CuPlan;
    use std::path::PathBuf;

    #[test]
    fn loopback_with_external_input_defaults_to_next() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/loopback_config.ron");
        let config = read_configuration(path.to_str().unwrap()).unwrap();
        let plan = CuPlan::from_config(&config).unwrap();
        assert_eq!(plan.missions["default"].delivery_offsets.len(), 1);
        assert_eq!(plan.missions["default"].delivery_offsets[&1], 1);
    }

    #[test]
    fn self_loop_delivery_survives_roundtrip() {
        for (field, expected) in [
            ("", ConnectionDelivery::Plus(1)),
            (", delivery: current", ConnectionDelivery::Current),
            (", delivery: plus(0)", ConnectionDelivery::Current),
            (", delivery: future", ConnectionDelivery::Future),
            (", delivery: plus(3)", ConnectionDelivery::Plus(3)),
        ] {
            let ron = format!(
                r#"(logging: (copperlist_count: 4), tasks: [(id: "A", type: "A")], cnx: [(src: "A", dst: "A", msg: "u32"{field})])"#
            );
            let config = CuConfig::deserialize_ron(&ron).unwrap();
            let restored = CuConfig::deserialize_ron(&config.serialize_ron().unwrap()).unwrap();
            let graph = restored.get_graph(None).unwrap();
            assert_eq!(graph.edges().next().unwrap().delivery, expected);
            if expected == ConnectionDelivery::Current {
                let error = CuPlan::from_config(&restored).unwrap_err().to_string();
                assert!(error.contains("A -> A"), "{error}");
            } else {
                CuPlan::from_config(&restored).unwrap();
            }
        }
    }

    #[test]
    fn cycle_error_offers_each_valid_ron_edit() {
        for names in [&["A", "B"][..], &["A", "B", "C"]] {
            let tasks = names
                .iter()
                .map(|id| format!("(id: {id:?}, type: {id:?})"))
                .collect::<Vec<_>>()
                .join(",");
            let edges: Vec<_> = names
                .iter()
                .zip(names.iter().cycle().skip(1))
                .enumerate()
                .map(|(i, (src, dst))| {
                    format!(r#"(src: {src:?}, dst: {dst:?}, msg: "Msg{i}", missions: ["robot"])"#)
                })
                .collect();
            let ron = format!(
                r#"(missions: [(id: "robot")], tasks: [{tasks}], cnx: [{}])"#,
                edges.join(",")
            );
            let config = CuConfig::deserialize_ron(&ron).unwrap();
            let error = CuPlan::from_config(&config).unwrap_err().to_string();
            let path = format!("{} -> A", names.join(" -> "));
            assert!(error.contains(&path), "{error}");
            for edge in edges {
                let suggestion = format!("{}, delivery: future)", edge.strip_suffix(')').unwrap());
                assert!(error.contains(&suggestion), "{error}");
                let fixed = CuConfig::deserialize_ron(&ron.replace(&edge, &suggestion)).unwrap();
                CuPlan::from_config(&fixed).unwrap();
            }
        }
    }
}
