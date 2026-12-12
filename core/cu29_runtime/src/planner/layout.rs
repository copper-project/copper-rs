//! Assign CopperList slots and bind the inputs of a validated execution order.

use super::{StepOrder, check_order};
use crate::config::{CuGraph, Flavor, Node, NodeId, TaskKind};
use crate::curuntime::{
    CuExecutionLoop, CuExecutionStep, CuExecutionUnit, CuInputMsg, CuOutputPack, CuStepPhase,
    CuTaskType, find_task_type_for_id,
};
use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec;
use alloc::vec::Vec;
use cu29_traits::{CuError, CuResult};

/// Layout of one node before any consumer inputs are bound.
struct NodeLayout<'a> {
    id: NodeId,
    node: &'a Node,
    task_type: CuTaskType,
    culist_index: u32,
    ports: Vec<(String, Option<String>)>,
}

/// Assign all output slots, then bind inputs against that complete layout.
pub(crate) fn plan_from_order(graph: &CuGraph, order: &StepOrder) -> CuResult<CuExecutionLoop> {
    let position = check_order(graph, order)?;
    let layout = output_layout(graph, order)?;

    // All consumers borrow the ports before the steps take ownership of them.
    let bindings = layout
        .iter()
        .map(|node| bind_inputs(graph, node.id, &layout, &position))
        .collect::<CuResult<Vec<_>>>()?;
    let steps = layout
        .into_iter()
        .zip(bindings)
        .map(|(entry, inputs)| {
            #[cfg(all(feature = "std", feature = "macro_debug"))]
            eprintln!(
                "  {:?} node {} → output index {}, inputs {inputs:?}",
                entry.task_type, entry.id, entry.culist_index
            );
            let (msg_types, src_channels) = entry.ports.into_iter().unzip();
            CuExecutionUnit::Step(Box::new(CuExecutionStep {
                node_id: entry.id,
                node: entry.node.clone(),
                task_type: entry.task_type,
                phase: CuStepPhase::default(),
                input_msg_indices_types: inputs,
                output_msg_pack: Some(CuOutputPack {
                    culist_index: entry.culist_index,
                    msg_types,
                    src_channels,
                }),
            }))
        })
        .collect();

    Ok(CuExecutionLoop {
        steps,
        loop_count: None,
    })
}

fn output_layout<'a>(graph: &'a CuGraph, order: &StepOrder) -> CuResult<Vec<NodeLayout<'a>>> {
    let mut layout = Vec::with_capacity(order.0.len());
    for (index, &id) in order.0.iter().enumerate() {
        let node = graph.get_node(id).expect("validated plan node");
        let task_type = find_task_type_for_id(graph, id)?;
        let ports = output_ports(graph, id, node, task_type)?;
        layout.push(NodeLayout {
            id,
            node,
            task_type,
            culist_index: index as u32,
            ports,
        });
    }
    Ok(layout)
}

fn bind_inputs(
    graph: &CuGraph,
    id: NodeId,
    layout: &[NodeLayout<'_>],
    position: &BTreeMap<NodeId, usize>,
) -> CuResult<Vec<CuInputMsg>> {
    let mut inputs = Vec::new();
    for (producer, edge_id, edge) in graph.incoming_connections(id) {
        let output = &layout[position[&producer]];
        let src_port = output
            .ports
            .iter()
            .position(|(msg, channel)| msg == &edge.msg && channel == &edge.src_channel)
            .ok_or_else(|| {
                CuError::from(format!(
                    "Missing output port for message '{}' on node '{}'",
                    edge.msg, edge.src
                ))
            })?;
        inputs.push(CuInputMsg {
            culist_index: output.culist_index,
            msg_type: edge.msg.clone(),
            src_port,
            edge_id,
            connection_order: edge.order,
            delivery: edge.delivery,
        });
    }
    // Edge ids are local to a mission. The serialized order defines the
    // input tuple across missions, with edge id breaking ties.
    inputs.sort_unstable_by_key(|input| (input.connection_order, input.edge_id));
    Ok(inputs)
}

fn output_ports(
    graph: &CuGraph,
    id: NodeId,
    node: &Node,
    task_type: CuTaskType,
) -> CuResult<Vec<(String, Option<String>)>> {
    if task_type == CuTaskType::Sink {
        return Ok(vec![("()".to_string(), None)]);
    }

    let ports = graph.get_node_output_ports_by_id(id)?;
    if !ports.is_empty() {
        return Ok(ports);
    }
    if node.get_flavor() == Flavor::Task && node.get_declared_task_kind().is_some() {
        return Ok(vec![(inferred_output_name(node, task_type), None)]);
    }
    Err(CuError::from(format!(
        "{task_type:?} node '{}' has no declared outputs",
        node.get_id()
    )))
}

/// Rust projection used by codegen when a declared task has no typed output.
fn inferred_output_name(node: &Node, task_type: CuTaskType) -> String {
    let task_trait = if node.get_declared_task_kind() == Some(TaskKind::Stateless) {
        "cu29::cutask::CuStatelessTask"
    } else if node.anytime().is_some() {
        "cu29::cutask_anytime::CuAnytimeTask"
    } else {
        match task_type {
            CuTaskType::Source => "cu29::cutask::CuSrcTask",
            CuTaskType::Regular => "cu29::cutask::CuTask",
            CuTaskType::Sink => unreachable!("sinks have a unit output slot"),
        }
    };
    let rust_type = node.get_type();
    format!(
        "<<{rust_type} as {task_trait}>::Output<'static> as cu29::cutask::CuSingleOutputMsg>::Payload"
    )
}
