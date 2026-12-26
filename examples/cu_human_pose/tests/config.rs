use cu29::config::read_configuration;
use std::path::Path;

#[test]
fn each_frame_is_recorded_once() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("copperconfig.ron");
    let config = read_configuration(path.to_str().unwrap()).unwrap();
    let graph = config.get_graph(None).unwrap();
    for (task_id, enabled) in [("camera", true), ("gst_to_image", false)] {
        let node = graph
            .get_node(graph.get_node_id_by_name(task_id).unwrap())
            .unwrap();
        assert_eq!(node.is_logging_enabled(), enabled, "{task_id}");
    }
}
