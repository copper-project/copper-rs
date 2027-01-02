/// Adds `#[copper_runtime(config = "path", subsystem = "id", sim_mode = false/true, ignore_resources = false/true)]`
/// to your application struct to generate the runtime.
/// if sim_mode is omitted, it is set to false.
/// if ignore_resources is omitted, it is set to false.
/// if `subsystem` is provided, `config` must point to a strict multi-Copper config and the
/// selected subsystem local config will be embedded into the generated runtime.
/// This will add a "runtime" field to your struct and implement the "new" and "run" methods.
#[proc_macro_attribute]
pub fn copper_runtime(args: TokenStream, input: TokenStream) -> TokenStream {
    #[cfg(feature = "macro_debug")]
    eprintln!("[entry]");
    // Emit only attributes understood by the downstream compiler. Applications
    // without cu29_build::setup() keep the compiler's default optimization policy.
    let optimized = rustversion::cfg!(since(1.101))
        && std::env::var("COPPER_OPT_LEVEL").is_ok_and(|level| level != "0");
    let optimize_setup = optimized.then(|| quote! { #[optimize(size)] });
    let optimize_iteration = optimized.then(|| quote! { #[optimize(speed)] });

    let mut application_struct = parse_macro_input!(input as ItemStruct);

    let application_name = &application_struct.ident;
    let builder_name = format_ident!("{}Builder", application_name);
    let runtime_args = match CopperRuntimeArgs::parse_tokens(args.into()) {
        Ok(runtime_args) => runtime_args,
        Err(err) => return err.to_compile_error().into(),
    };
    let config_file = runtime_args.config_path.clone();
    let sim_mode = runtime_args.sim_mode;
    let ignore_resources = runtime_args.ignore_resources;

    #[cfg(feature = "std")]
    let std = true;

    #[cfg(not(feature = "std"))]
    let std = false;
    let signal_handler = cfg!(feature = "signal-handler");
    let parallel_rt_enabled = cfg!(feature = "parallel-rt");
    let logstream_enabled = cfg!(feature = "logstream");
    let manual = cfg!(feature = "telemetry") && !cfg!(feature="async-cl-io") && !sim_mode && !logstream_enabled;
    let live_replay = std && sim_mode && (logstream_enabled || cfg!(feature="telemetry"));
    let clock_sync_enabled = cfg!(feature = "clock-sync");
    let rt_guard = rtsan_guard_tokens();

    if ignore_resources && !sim_mode {
        return return_error(
            "`ignore_resources` is only supported when `sim_mode` is enabled".to_string(),
        );
    }

    // Adds the generic parameter for the UnifiedLogger if this is a real application (not sim)
    // This allows to adapt either to the no-std (custom impl) and std (default file based one)
    // if !sim_mode {
    //     application_struct
    //         .generics
    //         .params
    //         .push(syn::parse_quote!(L: UnifiedLogWrite + 'static));
    // }

    let resolved_runtime_config = match resolve_runtime_config(&runtime_args) {
        Ok(resolved_runtime_config) => resolved_runtime_config,
        Err(e) => return return_error(e.to_string()),
    };
    let subsystem_code = resolved_runtime_config.subsystem_code;
    let subsystem_id = resolved_runtime_config.subsystem_id.clone();
    let config_features = resolved_runtime_config.active_features.clone();
    let static_config = cfg!(feature = "static-config");
    let copper_config_content = if static_config {
        String::new()
    } else {
        resolved_runtime_config.bundled_local_config_content.clone()
    };
    let copper_config = resolved_runtime_config.local_config;
    if copper_config.log_streaming.is_some() && !logstream_enabled {
        return return_error(
            "copperconfig.ron declares log_streaming but the cu29 'logstream' feature is disabled"
                .to_string(),
        );
    }
    if copper_config.log_streaming.is_some() && ignore_resources {
        return return_error(
            "log_streaming resource bindings cannot be used with ignore_resources".to_string(),
        );
    }
    if copper_config.runtime.as_ref().and_then(|r| r.clock_sync_config()).is_some() && !clock_sync_enabled {
        return return_error("runtime.clock requires the cu29 'clock-sync' feature".to_string());
    }
    let pipeline_selected = copper_config.planner_kind() == PlannerKind::Pipeline;
    if pipeline_selected && copper_config.runtime.as_ref().and_then(|r| r.clock_sync_config()).is_some() {
        return return_error("Clock synchronization requires the Serial planner".to_string());
    }
    if pipeline_selected && !(std && parallel_rt_enabled) {
        return return_error(
            "runtime planner kind Pipeline requires the cu29 'parallel-rt' feature".to_string(),
        );
    }
    let pipeline_max_in_flight = match copper_config.planner_config() {
        Some(planner) => match planner.configured_window(copper_config.logging.as_ref().and_then(|l| l.copperlist_count)) {
            Ok(limit) => limit,
            Err(error) => return return_error(error.to_string()),
        },
        None => 1,
    };
    let pipeline_max_in_flight_tokens =
        proc_macro2::Literal::usize_unsuffixed(pipeline_max_in_flight);
    let local_keyframe_logging_enabled = copper_config
        .logging
        .as_ref()
        .is_none_or(|logging| logging.enable_keyframe_logging && logging.enable_task_logging);
    // A feature-gated streaming destination may request keyframes even when the local archive
    // does not. Compile the capture path in that case; runtime output requirements keep it idle
    // when no logstream destination is configured.
    let keyframe_logging_enabled = local_keyframe_logging_enabled || logstream_enabled || manual || live_replay;

    let fixed_keyframes = static_config && !std && keyframe_logging_enabled;
    let keyframe_capacity = copper_config.logging.as_ref()
        .and_then(|logging| logging.keyframe_capacity).unwrap_or(4096);
    let fixed_module = quote!(::cu29::curuntime::fixed_keyframe);
    let fixed_field: Option<Field> = fixed_keyframes.then(|| parse_quote! {
        keyframe_capture: #fixed_module::FixedKeyFrameCapture<#keyframe_capacity>
    });
    let caller_root = utils::caller_crate_root();
    #[cfg(not(feature = "disable-critical-update-checks"))]
    critical_updates::check(&caller_root);
    let (git_commit, git_dirty) = detect_git_info(&caller_root);
    let git_commit_tokens = if let Some(commit) = git_commit {
        quote! { Some(#commit.to_string()) }
    } else {
        quote! { None }
    };
    let git_dirty_tokens = if let Some(dirty) = git_dirty {
        quote! { Some(#dirty) }
    } else {
        quote! { None }
    };
    let subsystem_code_literal = proc_macro2::Literal::u16_unsuffixed(subsystem_code);
    let subsystem_id_tokens = if let Some(subsystem_id) = subsystem_id.as_deref() {
        quote! { Some(#subsystem_id) }
    } else {
        quote! { None }
    };

    #[cfg(feature = "macro_debug")]
    eprintln!("[build monitor type]");
    let monitor_configs = copper_config.get_monitor_configs();
    let (monitor_type, monitor_instanciator_body) = if monitor_configs.is_empty() {
        (
            quote! { NoMonitor },
            quote! {
                let monitor_metadata = metadata.with_subsystem_id(#subsystem_id_tokens);
                let monitor = NoMonitor::new(monitor_metadata, runtime)
                    .expect("Failed to create NoMonitor.");
                monitor
            },
        )
    } else if monitor_configs.len() == 1 {
        let only_monitor_type = parse_str::<Type>(monitor_configs[0].get_type())
            .expect("Could not transform the monitor type name into a Rust type.");
        let monitor_config = if cfg!(feature = "static-config") {
            static_config::component(monitor_configs[0].get_config())
        } else {
            quote!(
                config
                    .get_monitor_configs()
                    .first()
                    .and_then(|entry| entry.get_config().cloned())
            )
        };
        (
            quote! { #only_monitor_type },
            quote! {
                let monitor_metadata = metadata.with_monitor_config(
                    #monitor_config
                )
                .with_subsystem_id(#subsystem_id_tokens);
                let monitor = #only_monitor_type::new(monitor_metadata, runtime)
                    .expect("Failed to create the given monitor.");
                monitor
            },
        )
    } else {
        let monitor_types: Vec<Type> = monitor_configs
            .iter()
            .map(|monitor_config| {
                parse_str::<Type>(monitor_config.get_type())
                    .expect("Could not transform the monitor type name into a Rust type.")
            })
            .collect();
        let monitor_bindings: Vec<Ident> = (0..monitor_types.len())
            .map(|idx| format_ident!("__cu_monitor_{idx}"))
            .collect();
        let monitor_indices: Vec<syn::Index> =
            (0..monitor_types.len()).map(syn::Index::from).collect();

        let monitor_builders: Vec<proc_macro2::TokenStream> = monitor_types
            .iter()
            .zip(monitor_bindings.iter())
            .zip(monitor_indices.iter())
            .map(|((monitor_ty, monitor_binding), monitor_idx)| {
                let entry = if cfg!(feature = "static-config") {
                    static_config::component(
                        monitor_configs[monitor_idx.index as usize].get_config(),
                    )
                } else {
                    quote!(config
                        .get_monitor_configs()
                        .get(#monitor_idx)
                        .and_then(|entry| entry.get_config().cloned()))
                };
                quote! {
                    let __cu_monitor_cfg_entry = #entry;
                    let __cu_monitor_metadata = metadata
                        .clone()
                        .with_monitor_config(__cu_monitor_cfg_entry)
                        .with_subsystem_id(#subsystem_id_tokens);
                    let #monitor_binding = #monitor_ty::new(__cu_monitor_metadata, runtime.clone())
                    .expect("Failed to create one of the configured monitors.");
                }
            })
            .collect();
        let tuple_type: TypeTuple = parse_quote! { (#(#monitor_types),*,) };
        (
            quote! { #tuple_type },
            quote! {
                #(#monitor_builders)*
                let monitor: #tuple_type = (#(#monitor_bindings),*,);
                monitor
            },
        )
    };

    let transitions = copper_config.mission_transitions();
    let live_ids = missions::continuous_ids(&transitions);
    let live_count = live_ids.len();
    let live_init = (live_count != 0).then(||quote!{ __cu_live: [false;#live_count], });
    // This is common for all the mission as it will be inserted in the respective modules with their local CuTasks, CuStampedDataSet etc...
    #[cfg(feature = "macro_debug")]
    eprintln!("[build runtime field]");
    // add that to a new field
    let runtime_field: Field = if sim_mode {
        parse_quote! {
            copper_runtime: cu29::curuntime::CuRuntime<CuSimTasks, CuBridges, CuStampedDataSet, #monitor_type, __CU_STORAGE_COUNT>
        }
    } else {
        parse_quote! {
            copper_runtime: cu29::curuntime::CuRuntime<CuTasks, CuBridges, CuStampedDataSet, #monitor_type, __CU_STORAGE_COUNT>
        }
    };
    let lifecycle_sink_field: Field = parse_quote! {
        runtime_lifecycle_sink: Option<Box<::cu29::curuntime::RuntimeLifecycleSink>>
    };
    let logger_runtime_field: Field = parse_quote! {
        logger_runtime: cu29::prelude::LoggerRuntime
    };

    #[cfg(feature = "macro_debug")]
    eprintln!("[match struct anonymity]");
    match &mut application_struct.fields {
        Named(fields_named) => {
            fields_named.named.push(runtime_field);
            if live_count != 0 {
                fields_named.named.push(parse_quote!{ pub(super) __cu_live: [bool;#live_count] });
            }
            fields_named.named.extend(fixed_field);
            fields_named.named.push(lifecycle_sink_field);
            fields_named.named.push(parse_quote! { lifecycle_running: bool });
            fields_named.named.push(parse_quote! { shutdown_completed: bool });
            fields_named.named.push(parse_quote! { stop_reason: ::cu29::curuntime::RuntimeStopReason });
            fields_named.named.push(logger_runtime_field);
            if manual { fields_named.named.push(parse_quote!{manual_telemetry: Option<::cu29::logstream::manual::ManualTelemetry>}); }
            if clock_sync_enabled {
                fields_named.named.push(parse_quote! { clock_maintenance: Option<::cu29::clock_sync::ClockMaintenance> });
                if sim_mode { fields_named.named.push(parse_quote! { replay_clock_sync: Option<::cu29::clock::sync::ClockSync> }); }
            }
        }
        Unnamed(fields_unnamed) => {
            fields_unnamed.unnamed.push(runtime_field);
            fields_unnamed.unnamed.extend(fixed_field);
            fields_unnamed.unnamed.push(lifecycle_sink_field);
            fields_unnamed.unnamed.push(parse_quote! { lifecycle_running: bool });
            fields_unnamed.unnamed.push(parse_quote! { shutdown_completed: bool });
            fields_unnamed.unnamed.push(parse_quote! { stop_reason: ::cu29::curuntime::RuntimeStopReason });
            fields_unnamed.unnamed.push(logger_runtime_field);
            if manual { fields_unnamed.unnamed.push(parse_quote!{manual_telemetry: Option<::cu29::logstream::manual::ManualTelemetry>}); }
            if clock_sync_enabled {
                fields_unnamed.unnamed.push(parse_quote! { clock_maintenance: Option<::cu29::clock_sync::ClockMaintenance> });
                if sim_mode { fields_unnamed.unnamed.push(parse_quote! { replay_clock_sync: Option<::cu29::clock::sync::ClockSync> }); }
            }
        }
        Fields::Unit => {
            panic!(
                "This struct is a unit struct, it should have named or unnamed fields. use struct Something {{}} and not struct Something;"
            )
        }
    };

    let all_missions = sorted_mission_graphs(&copper_config);
    let constant_modules = match build_constant_modules(&copper_config.constants) {
        Ok(modules) => modules,
        Err(error) => return return_error(error.to_string()),
    };
    let constant_fingerprints = match copper_config
        .constants
        .iter()
        .map(|constant| {
            constant.semantic_fingerprint().map(|fingerprint| {
                (
                    constant.module_path().to_string(),
                    constant.id().to_string(),
                    fingerprint,
                )
            })
        })
        .collect::<Result<Vec<_>, _>>()
    {
        Ok(fingerprints) => fingerprints,
        Err(error) => return return_error(error),
    };
    let task_input_layouts = match collect_task_input_layouts(&all_missions) {
        Ok(layouts) => layouts,
        Err(e) => return return_error(e.to_string()),
    };
    let selected_plan = match cu29_runtime::planner::CuPlan::from_config(&copper_config) {
        Ok(plan) => plan,
        Err(error) => return return_error(format!("Could not compute copperlist plan: {error}")),
    };
    let mut migration_slots = BTreeMap::new();
    let mut all_missions_tokens = Vec::<proc_macro2::TokenStream>::new();
    for (mission_index, (mission, graph)) in all_missions.iter().enumerate() {
        let mission_index = mission_index as u32;
        let mission_names = all_missions.iter().map(|(name, _)| name.as_str()).collect::<Vec<_>>();
        let git_commit_tokens = git_commit_tokens.clone();
        let git_dirty_tokens = git_dirty_tokens.clone();
        let mission_mod = parse_str::<Ident>(mission.as_str())
            .expect("Could not make an identifier of the mission name");
        let mission_constant_contents = constant_modules.child_contents(&mission_mod);

        #[cfg(feature = "macro_debug")]
        eprintln!("[extract tasks ids & types]");
        let task_specs = match CuTaskSpecSet::from_graph(graph) {
            Ok(specs) => specs,
            Err(e) => return return_error(e.to_string()),
        };

        // Configure bus subscriptions even when the application polls them
        // directly. Only graph edges schedule receives into the CopperList.
        let mut culist_channel_usage = resolved_runtime_config.bus_receivers.clone();
        culist_channel_usage.extend(collect_bridge_channel_usage(graph));
        let mut culist_bridge_specs =
            build_bridge_specs(&copper_config, graph, &culist_channel_usage);
        for bridge in &mut culist_bridge_specs {
            for (channels, direction) in [
                (&mut bridge.tx_channels, BridgeChannelDirection::Tx),
                (&mut bridge.rx_channels, BridgeChannelDirection::Rx),
            ] {
                for channel in channels {
                    channel.bus = resolved_runtime_config.bus_channels.get(&BridgeChannelKey {
                        bridge_id: bridge.id.clone(), channel_id: channel.id.clone(), direction,
                    }).cloned();
                }
            }
        }
        let (culist_plan, culist_exec_entities, culist_plan_to_original, culist_schedule) =
            match build_execution_plan_with_schedule(
                &copper_config,
                graph,
                mission,
                &mut culist_bridge_specs,
            ) {
                Ok(plan) => plan,
                Err(e) => {
                    return return_error(format!(
                        "Could not compute copperlist plan for mission '{mission}': {e}"
                    ));
                }
            };
        let lane_plan = culist_schedule.lanes.as_ref();
        let distributed_selected = lane_plan.is_some() && !sim_mode;
        if distributed_selected && !(std && parallel_rt_enabled) {
            return return_error(format!(
                "Mission '{mission}': this plan requires the cu29 'parallel-rt' feature"
            ));
        }
        let mut task_specs = task_specs;
        for entry in &culist_schedule.background {
            let Some(index) = task_specs.ids.iter().position(|id| *id == entry.task) else {
                return return_error(format!(
                    "Mission '{mission}': background plan entry names unknown task '{}'",
                    entry.task
                ));
            };
            if let CuPlanBackgroundResult::Lag { lag } = entry.result {
                if lag != 1 || entry.max_running != 1 {
                    return return_error(format!(
                        "Mission '{mission}': background task '{}' asks for result lag {lag} with max_running {}; this runtime implements lag 1 with max_running 1.",
                        entry.task, entry.max_running
                    ));
                }
                task_specs.background_result_lags[index] = Some(lag);
            }
        }
        let task_specs = task_specs;
        if !transitions.is_empty() {
            let value = distributed_selected.then(|| quote!(.value));
            for (index,id) in task_specs.ids.iter().enumerate() {
                let slot = syn::Index::from(index);
                migration_slots.insert((mission.clone(), id.clone()), quote!(tasks.#slot #value));
            }
            for bridge in &culist_bridge_specs {
                let slot = syn::Index::from(bridge.tuple_index);
                migration_slots.insert((mission.clone(),bridge.id.clone()), quote!(bridges.#slot #value));
            }
        }
        let schedule_max_in_flight = lane_plan
            .map(|plan| plan.max_in_flight as usize)
            .unwrap_or(1);
        let async_output = std && cfg!(feature = "async-cl-io") && (logstream_enabled || copper_config.logging.as_ref().is_none_or(|l| l.enable_task_logging));
        let copperlist_count = match selected_plan.missions[mission].copperlist_capacity(&copper_config, async_output, sim_mode) {
            Ok(capacity) => capacity.slots,
            Err(error) => return return_error(format!("Mission '{mission}': {error}")),
        };
        let copperlist_count_tokens = proc_macro2::Literal::usize_unsuffixed(copperlist_count);
        let schedule_max_in_flight_tokens =
            proc_macro2::Literal::usize_unsuffixed(schedule_max_in_flight);

        // Single-input/single-output arity is validated at configuration time
        // (config.rs validate_anytime_graph), before the plan is built.

        // Per-node refine totals and each refine step's 1-based ordinal: the
        // emitter bakes `k` and last-ness in as literals while walking the
        // plan — the runtime carries no counter.
        // One walk: the running counter's final value per node is that node's total.
        let (anytime_refine_ordinals, anytime_refine_totals): (
            Vec<Option<u32>>,
            HashMap<NodeId, u32>,
        ) = {
            let mut running: HashMap<NodeId, u32> = HashMap::new();
            let ordinals = culist_plan
                .steps
                .iter()
                .map(|unit| match unit {
                    CuExecutionUnit::Step(step) if step.phase == CuStepPhase::AnytimeRefine => {
                        let ordinal = running.entry(step.node_id).or_insert(0u32);
                        *ordinal += 1;
                        Some(*ordinal)
                    }
                    _ => None,
                })
                .collect();
            (ordinals, running)
        };

        let task_names = collect_task_names(graph);
        let (culist_call_order, node_output_positions) = collect_culist_metadata(
            &culist_plan,
            &culist_exec_entities,
            &mut culist_bridge_specs,
            &culist_plan_to_original,
        );

        #[cfg(feature = "macro_debug")]
        {
            eprintln!("[runtime plan for mission {mission}]");
            eprintln!("{culist_plan:?}");
        }

        let culist_support: proc_macro2::TokenStream = gen_culist_support(
            CuListSupportOptions {
                schedule: &culist_schedule,
                reservation_horizon: culist_schedule.reservation_horizon,
                cuconfig: &copper_config,
                distributed: distributed_selected,
                output_packs: extract_output_packs(&culist_plan),
            },
            Some(mission.as_str()),
            &culist_plan,
            &culist_call_order,
            &node_output_positions,
            &task_names,
            &culist_bridge_specs,
        );

        let (
            resources_module,
            resources_instanciator_fn,
            task_resource_mappings,
            bridge_resource_mappings,
            logstream_resource_specs,
        ) = if ignore_resources {
            let bundle_specs: Vec<BundleSpec> = Vec::new();
            let resource_specs: Vec<ResourceKeySpec> = Vec::new();
            let (resources_module, resources_instanciator_fn) =
                match build_resources_module(&bundle_specs) {
                    Ok(tokens) => tokens,
                    Err(e) => return return_error(e.to_string()),
                };
            let task_resource_mappings =
                match build_task_resource_mappings(&resource_specs, &task_specs, sim_mode) {
                    Ok(tokens) => tokens,
                    Err(e) => return return_error(e.to_string()),
                };
            let bridge_resource_mappings =
                build_bridge_resource_mappings(&resource_specs, &culist_bridge_specs, sim_mode);
            (
                resources_module,
                resources_instanciator_fn,
                task_resource_mappings,
                bridge_resource_mappings,
                Vec::new(),
            )
        } else {
            let bundle_specs = match build_bundle_specs(&copper_config, mission.as_str()) {
                Ok(specs) => specs,
                Err(e) => return return_error(e.to_string()),
            };

            let resource_specs = match collect_resource_specs(
                graph,
                &task_specs,
                &culist_bridge_specs,
                &bundle_specs,
            ) {
                Ok(specs) => specs,
                Err(e) => return return_error(e.to_string()),
            };

            let (resources_module, resources_instanciator_fn) =
                match build_resources_module(&bundle_specs) {
                    Ok(tokens) => tokens,
                    Err(e) => return return_error(e.to_string()),
                };
            let task_resource_mappings =
                match build_task_resource_mappings(&resource_specs, &task_specs, sim_mode) {
                    Ok(tokens) => tokens,
                    Err(e) => return return_error(e.to_string()),
                };
            let bridge_resource_mappings =
                build_bridge_resource_mappings(&resource_specs, &culist_bridge_specs, sim_mode);
            let logstream_resource_specs = if sim_mode {
                Vec::new()
            } else {
                match build_logstream_resource_specs(
                    &copper_config,
                    mission.as_str(),
                    &resource_specs,
                ) {
                    Ok(specs) => specs,
                    Err(e) => return return_error(e.to_string()),
                }
            };
            (
                resources_module,
                resources_instanciator_fn,
                task_resource_mappings,
                bridge_resource_mappings,
                logstream_resource_specs,
            )
        };

        #[cfg(feature = "clock-sync")]
        let clock_reference_factory = match clock_sync::factory(&copper_config, mission, sim_mode) {
            Ok(factory) => Some(factory), Err(error) => return return_error(error.to_string()),
        };
        #[cfg(not(feature = "clock-sync"))]
        let clock_reference_factory: Option<proc_macro2::TokenStream> = None;
        let clock_maintenance_field = clock_sync_enabled.then(|| quote! { pub clock_maintenance: Option<::cu29::clock_sync::ClockMaintenance>, });
        let clock_maintenance_none = clock_sync_enabled.then(|| quote! { clock_maintenance: None, });
        let clock_maintenance_destructure = clock_sync_enabled.then(|| quote! { mut clock_maintenance, });
        let clock_maintenance_init = clock_sync_enabled.then(|| quote! { clock_maintenance, });
        let replay_clock_init = (clock_sync_enabled && sim_mode).then(|| quote! { replay_clock_sync: None, });
        let clock_maintenance_compat = (clock_sync_enabled && !sim_mode).then(|| quote! {
            if clock_maintenance.is_none() {
                if let Some((reference, settings)) = #mission_mod::clock_reference_instanciator(&config, &mut resources)? {
                    clock_maintenance = Some(::cu29::clock_sync::ClockMaintenance::new(reference, clock.clone(), settings)?);
                }
            }
        });
        let clock_start = (clock_sync_enabled && !sim_mode).then(|| quote! {
            if let Some(maintenance) = &mut self.clock_maintenance { maintenance.start()?; }
            let next_id = self.copper_runtime.copperlists_manager.next_cl_id();
            let record = self.clock_maintenance.as_mut().and_then(|maintenance| maintenance.take_record(next_id));
            if let Some(record) = record { self.log_runtime_lifecycle_event(RuntimeLifecycleEvent::ClockSync(record))?; }
        });
        let clock_stop = (clock_sync_enabled && !sim_mode).then(|| quote! {
            if let Some(maintenance) = &mut self.clock_maintenance { maintenance.stop()?; }
        });
        let clock_maintain = (clock_sync_enabled && !sim_mode).then(|| quote! {
            let clock_result = self.clock_maintenance.as_mut().map(|maintenance| maintenance.maintain()).transpose();
            let next_id = self.copper_runtime.copperlists_manager.next_cl_id();
            let record = self.clock_maintenance.as_mut().and_then(|maintenance| maintenance.take_record(next_id));
            if let Some(record) = record { self.log_runtime_lifecycle_event(RuntimeLifecycleEvent::ClockSync(record))?; }
            clock_result?;
        });

        let task_ids = task_specs.ids.clone();
        let autogenerated_output_warnings: Vec<proc_macro2::TokenStream> = task_specs
            .ids
            .iter()
            .zip(task_specs.cutypes.iter())
            .zip(task_specs.stateless_flags.iter())
            .zip(task_specs.autogenerated_output_flags.iter())
            .filter_map(|(((task_id, task_kind), stateless), autogenerated)| {
                if !*autogenerated {
                    return None;
                }
                let warn_ident = format_ident!(
                    "__CU_AUTOGEN_FLOATING_OUTPUT_WARNING__{}",
                    config_id_to_enum(task_id)
                );
                let kind_str = match task_kind {
                    CuTaskType::Source => "source",
                    CuTaskType::Regular if *stateless => "stateless_task",
                    CuTaskType::Regular => "task",
                    CuTaskType::Sink => return None,
                };
                let note = format!(
                    "Task '{task_id}' is declared as kind '{kind_str}' but has no declared outputs. Copper synthesized a hidden floating output slot from the task trait. Add a real consumer or `dst: \"__nc__\"` if you want this to stay explicit."
                );
                Some(quote! {
                    #[allow(dead_code)]
                    #[deprecated(note = #note)]
                    const #warn_ident: () = ();
                    const _: () = {
                        let _ = #warn_ident;
                    };
                })
            })
            .collect();
        let ids = build_monitored_ids(&task_ids, &mut culist_bridge_specs);
        let parallel_rt_stage_entries = if distributed_selected {
            match build_parallel_rt_stage_entries(
                &culist_plan,
                &culist_exec_entities,
                &task_specs,
                &culist_bridge_specs,
            ) {
                Ok(entries) => entries,
                Err(e) => return return_error(e.to_string()),
            }
        } else {
            Vec::new()
        };
        let parallel_rt_metadata_defs = if std {
            Some(quote! {
                pub const PARALLEL_RT_STAGES: &'static [cu29::parallel_rt::ParallelRtStageMetadata] =
                    &[#( #parallel_rt_stage_entries ),*];
                pub const PARALLEL_RT_METADATA: cu29::parallel_rt::ParallelRtMetadata =
                    cu29::parallel_rt::ParallelRtMetadata::new(
                        PARALLEL_RT_STAGES,
                        #schedule_max_in_flight_tokens,
                    );
            })
        } else {
            None
        };
        let monitored_component_entries: Vec<proc_macro2::TokenStream> = ids
            .iter()
            .enumerate()
            .map(|(idx, id)| {
                let id_lit = LitStr::new(id, Span::call_site());
                if idx < task_specs.task_types.len() {
                    let task_ty = &task_specs.task_types[idx];
                    let component_type = match task_specs.cutypes[idx] {
                        CuTaskType::Source => quote! { cu29::monitoring::ComponentType::Source },
                        CuTaskType::Regular => quote! { cu29::monitoring::ComponentType::Task },
                        CuTaskType::Sink => quote! { cu29::monitoring::ComponentType::Sink },
                    };
                    quote! {
                        cu29::monitoring::MonitorComponentMetadata::new(
                            #id_lit,
                            #component_type,
                            Some(stringify!(#task_ty)),
                        )
                    }
                } else {
                    quote! {
                        cu29::monitoring::MonitorComponentMetadata::new(
                            #id_lit,
                            cu29::monitoring::ComponentType::Bridge,
                            None,
                        )
                    }
                }
            })
            .collect();
        let culist_component_mapping = match build_monitor_culist_component_mapping(
            &culist_plan,
            &culist_exec_entities,
            &culist_bridge_specs,
        ) {
            Ok(mapping) => mapping,
            Err(e) => return return_error(e),
        };

        let runtime_task_types: Vec<Type> = (0..task_specs.ids.len())
            .map(|index| runtime_task_type_for_index(&task_specs, graph, index, sim_mode))
            .collect();

        let task_reflect_read_arms: Vec<proc_macro2::TokenStream> = task_specs
            .ids
            .iter()
            .enumerate()
            .map(|(index, task_id)| {
                let task_index = syn::Index::from(index);
                let task_id_lit = LitStr::new(task_id, Span::call_site());
                let value = distributed_selected.then(|| quote!(.value));
                quote! {
                    #task_id_lit => Some(&self.copper_runtime.tasks.#task_index #value as &dyn cu29::reflect::Reflect),
                }
            })
            .collect();

        let task_reflect_write_arms: Vec<proc_macro2::TokenStream> = task_specs
            .ids
            .iter()
            .enumerate()
            .map(|(index, task_id)| {
                let task_index = syn::Index::from(index);
                let task_id_lit = LitStr::new(task_id, Span::call_site());
                let value = distributed_selected.then(|| quote!(.value));
                quote! {
                    #task_id_lit => Some(&mut self.copper_runtime.tasks.#task_index #value as &mut dyn cu29::reflect::Reflect),
                }
            })
            .collect();

        let task_debug_state_type_path_arms: Vec<proc_macro2::TokenStream> = task_specs
            .ids
            .iter()
            .zip(runtime_task_types.iter())
            .enumerate()
            .map(|(index, (task_id, task_type))| {
                let task_id_lit = LitStr::new(task_id, Span::call_site());
                let task_trait = task_trait_for_specs(&task_specs, index);
                quote! {
                    #task_id_lit => Some(<#task_type as #task_trait>::debug_state_type_path()),
                }
            })
            .collect();

        let task_debug_state_read_arms: Vec<proc_macro2::TokenStream> = task_specs
            .ids
            .iter()
            .zip(runtime_task_types.iter())
            .enumerate()
            .map(|(index, (task_id, task_type))| {
                let task_index = syn::Index::from(index);
                let task_id_lit = LitStr::new(task_id, Span::call_site());
                let task_trait = task_trait_for_specs(&task_specs, index);
                let value = distributed_selected.then(|| quote!(.value));
                quote! {
                    #task_id_lit => Some(
                        <#task_type as #task_trait>::with_debug_state(
                            &self.copper_runtime.tasks.#task_index #value,
                            f,
                        )
                    ),
                }
            })
            .collect();

        let task_debug_state_registration_calls: Vec<proc_macro2::TokenStream> = task_specs
            .ids
            .iter()
            .enumerate()
            .map(|(index, _)| {
                let task_type = &runtime_task_types[index];
                let task_trait = task_trait_for_specs(&task_specs, index);
                quote! {
                    <#task_type as #task_trait>::register_debug_state_types(registry);
                }
            })
            .collect();

        let mut reflect_registry_types: BTreeMap<String, Type> = BTreeMap::new();
        let mut add_reflect_type = |ty: Type| {
            let key = quote! { #ty }.to_string();
            reflect_registry_types.entry(key).or_insert(ty);
        };

        let mut sim_bridge_channel_decls = Vec::<proc_macro2::TokenStream>::new();
        let bridge_runtime_types: Vec<Type> = culist_bridge_specs
            .iter()
            .map(|spec| {
                if sim_mode && !spec.run_in_sim {
                    let (tx_set_ident, tx_id_ident, rx_set_ident, rx_id_ident) =
                        sim_bridge_channel_set_idents(spec.tuple_index);

                    if !spec.tx_channels.is_empty() {
                        let tx_entries = spec.tx_channels.iter().map(|channel| {
                            let entry_ident = Ident::new(
                                &channel.const_ident.to_string().to_lowercase(),
                                Span::call_site(),
                            );
                            let msg_type = &channel.msg_type;
                            quote! { #entry_ident => #msg_type, }
                        });
                        sim_bridge_channel_decls.push(quote! {
                            cu29::tx_channels! {
                                pub struct #tx_set_ident : #tx_id_ident {
                                    #(#tx_entries)*
                                }
                            }
                        });
                    }

                    if !spec.rx_channels.is_empty() {
                        let rx_entries = spec.rx_channels.iter().map(|channel| {
                            let entry_ident = Ident::new(
                                &channel.const_ident.to_string().to_lowercase(),
                                Span::call_site(),
                            );
                            let msg_type = &channel.msg_type;
                            quote! { #entry_ident => #msg_type, }
                        });
                        sim_bridge_channel_decls.push(quote! {
                            cu29::rx_channels! {
                                pub struct #rx_set_ident : #rx_id_ident {
                                    #(#rx_entries)*
                                }
                            }
                        });
                    }
                }
                runtime_bridge_type_for_spec(spec, sim_mode)
            })
            .collect();
        let sim_bridge_channel_defs = quote! { #(#sim_bridge_channel_decls)* };

        for (bridge_index, bridge_spec) in culist_bridge_specs.iter().enumerate() {
            add_reflect_type(bridge_runtime_types[bridge_index].clone());
            for channel in bridge_spec
                .rx_channels
                .iter()
                .chain(bridge_spec.tx_channels.iter())
            {
                add_reflect_type(channel.msg_type.clone());
            }
        }

        for output_pack in extract_output_packs(&culist_plan) {
            for msg_type in output_pack.msg_types {
                add_reflect_type(msg_type);
            }
        }

        let reflect_type_registration_calls: Vec<proc_macro2::TokenStream> = reflect_registry_types
            .values()
            .map(|ty| {
                quote! {
                    registry.register::<#ty>();
                }
            })
            .collect();

        let bridge_component_types: Vec<Type> = if distributed_selected {
            bridge_runtime_types
                .iter()
                .map(|ty| parse_quote! { cu29::copperlist::ComponentRegion<#ty> })
                .collect()
        } else {
            bridge_runtime_types.clone()
        };
        let bridges_type_tokens: proc_macro2::TokenStream = if bridge_component_types.is_empty() {
            quote! { () }
        } else {
            let tuple: TypeTuple = parse_quote! { (#(#bridge_component_types),*,) };
            quote! { #tuple }
        };

        let bridge_binding_idents: Vec<Ident> = culist_bridge_specs
            .iter()
            .enumerate()
            .map(|(idx, _)| format_ident!("bridge_{idx}"))
            .collect();

        let bridge_init_statements: Vec<proc_macro2::TokenStream> = culist_bridge_specs
            .iter()
            .enumerate()
            .map(|(idx, spec)| {
                let binding_ident = &bridge_binding_idents[idx];
                let bridge_mapping_ref = bridge_resource_mappings.refs[idx].clone();
                let bridge_type = &bridge_runtime_types[idx];
                let bridge_name = spec.id.clone();
                let config_index = syn::Index::from(spec.config_index);
                let binding_error = LitStr::new(
                    &format!("Failed to bind resources for bridge '{}'", bridge_name),
                    Span::call_site(),
                );
                let original_bridge = &copper_config.bridges[spec.config_index];
                let bridge_params = if static_config {
                    let cfg = static_config::component(original_bridge.config.as_ref());
                    quote!(#cfg.as_ref())
                } else {
                    quote!(bridge_cfg.config.as_ref())
                };
                let mut addressing = Vec::new();
                if !sim_mode || spec.run_in_sim {
                    for channel in &spec.tx_channels {
                        let Some(bus) = &channel.bus else { continue };
                        if bus.targets.is_empty() { continue; }
                        let id = &channel.const_ident;
                        let wire = &bus.wire_type;
                        let targets = bus.targets.iter().map(|(code,count)| quote!((#code,#count)));
                        addressing.push(quote! {
                            bridge.configure_addressed_tx::<#wire>(&<#bridge_type as cu29::cubridge::CuBridge>::Tx::#id, &[#(#targets),*])?;
                        });
                    }
                    for channel in &spec.rx_channels {
                        if let Some(bus) = &channel.bus
                            && let Some((_, count)) = bus.targets.iter()
                                .find(|(code, _)| *code == resolved_runtime_config.subsystem_code)
                        {
                            let id = &channel.const_ident;
                            addressing.push(quote! {
                                bridge.configure_addressed_rx(&<#bridge_type as cu29::cubridge::CuBridge>::Rx::#id, #count)?;
                            });
                        }
                    }
                }
                let mutable = (!addressing.is_empty()).then(|| quote!(mut));
                let tx_configs: Vec<proc_macro2::TokenStream> = spec
                    .tx_channels
                    .iter()
                    .map(|channel| {
                        let const_ident = &channel.const_ident;
                        let channel_name = channel.id.clone();
                        let channel_config_index = syn::Index::from(channel.config_index);
                        if cfg!(feature = "static-config") {
                            let BridgeChannelConfigRepresentation::Tx { route, config, .. } =
                                &original_bridge.channels[channel.config_index]
                            else { unreachable!("validated channel direction") };
                            let route = route.as_ref().map_or_else(|| quote!(None), |v| quote!(Some(#v.into())));
                            let params = static_config::component(config.as_ref());
                            return quote! {
                                cu29::cubridge::BridgeChannelConfig::from_static(
                                    &<#bridge_type as cu29::cubridge::CuBridge>::Tx::#const_ident,
                                    #route, #params,
                                )
                            };
                        }
                        quote! {
                            {
                        let (channel_route, channel_config) = match &bridge_cfg.channels[#channel_config_index] {
                            cu29::config::BridgeChannelConfigRepresentation::Tx { route, config, .. } => {
                                (route.clone(), config.clone())
                                    }
                                    _ => panic!(
                                        "Bridge '{}' channel '{}' expected to be Tx",
                                        #bridge_name,
                                        #channel_name
                                    ),
                                };
                                cu29::cubridge::BridgeChannelConfig::from_static(
                                    &<#bridge_type as cu29::cubridge::CuBridge>::Tx::#const_ident,
                                    channel_route,
                                    channel_config,
                                )
                            }
                        }
                    })
                    .collect();
                let rx_configs: Vec<proc_macro2::TokenStream> = spec
                    .rx_channels
                    .iter()
                    .map(|channel| {
                        let const_ident = &channel.const_ident;
                        let channel_name = channel.id.clone();
                        let payload = channel.wire_type(sim_mode, spec.run_in_sim);
                        let channel_config_index = syn::Index::from(channel.config_index);
                        if cfg!(feature = "static-config") {
                            let BridgeChannelConfigRepresentation::Rx { route, config, .. } =
                                &original_bridge.channels[channel.config_index]
                            else { unreachable!("validated channel direction") };
                            let route = route.as_ref().map_or_else(|| quote!(None), |v| quote!(Some(#v.into())));
                            let params = static_config::component(config.as_ref());
                            return quote! {
                                cu29::cubridge::BridgeChannelConfig::from_static::<cu29::cubridge::BridgeChannel<_, #payload>>(
                                    &<#bridge_type as cu29::cubridge::CuBridge>::Rx::#const_ident,
                                    #route, #params,
                                )
                            };
                        }
                        quote! {
                            {
                                let (channel_route, channel_config) = match &bridge_cfg.channels[#channel_config_index] {
                                    cu29::config::BridgeChannelConfigRepresentation::Rx { route, config, .. } => {
                                        (route.clone(), config.clone())
                                    }
                                    _ => panic!(
                                        "Bridge '{}' channel '{}' expected to be Rx",
                                        #bridge_name,
                                        #channel_name
                                    ),
                                };
                                cu29::cubridge::BridgeChannelConfig::from_static::<cu29::cubridge::BridgeChannel<_, #payload>>(
                                    &<#bridge_type as cu29::cubridge::CuBridge>::Rx::#const_ident,
                                    channel_route,
                                    channel_config,
                                )
                            }
                        }
                    })
                    .collect();
                let find_bridge = (!static_config).then(|| quote! {
                    let bridge_cfg = config.bridges.get(#config_index).expect("compiled bridge configuration");
                });
                quote! {
                    let #binding_ident = {
                        #find_bridge
                        let bridge_mapping = #bridge_mapping_ref;
                        let bridge_resources = <<#bridge_type as cu29::cubridge::CuBridge>::Resources<'_> as ResourceBindings>::from_bindings(
                            resources,
                            bridge_mapping,
                        )
                        .map_err(|e| cu29::CuError::new_with_cause(#binding_error, e))?;
                        let tx_channels: &[cu29::cubridge::BridgeChannelConfig<
                            <<#bridge_type as cu29::cubridge::CuBridge>::Tx as cu29::cubridge::BridgeChannelSet>::Id,
                        >] = &[#(#tx_configs),*];
                        let rx_channels: &[cu29::cubridge::BridgeChannelConfig<
                            <<#bridge_type as cu29::cubridge::CuBridge>::Rx as cu29::cubridge::BridgeChannelSet>::Id,
                        >] = &[#(#rx_configs),*];
                        let #mutable bridge = <#bridge_type as cu29::cubridge::CuBridge>::new(
                            #bridge_params,
                            tx_channels,
                            rx_channels,
                            bridge_resources,
                        )?;
                        #(#addressing)*
                        bridge
                    };
                }
            })
            .collect();

        let bridges_instanciator = if culist_bridge_specs.is_empty() {
            quote! {
                pub fn bridges_instanciator(_config: &CuConfig, resources: &mut ResourceManager) -> CuResult<CuBridges> {
                    let _ = resources;
                    Ok(())
                }
            }
        } else {
            let bridge_bindings = bridge_binding_idents.iter().map(|binding| {
                if distributed_selected {
                    quote! { cu29::copperlist::ComponentRegion::new(#binding) }
                } else {
                    quote! { #binding }
                }
            });
            quote! {
                pub fn bridges_instanciator(config: &CuConfig, resources: &mut ResourceManager) -> CuResult<CuBridges> {
                    #(#bridge_init_statements)*
                    Ok((#(#bridge_bindings),*,))
                }
            }
        };

        let all_sim_tasks_types = runtime_task_types.clone();

        #[cfg(feature = "macro_debug")]
        eprintln!("[build task tuples]");

        let task_types: Vec<Type> = if distributed_selected {
            task_specs
                .task_types
                .iter()
                .map(|ty| parse_quote! { cu29::copperlist::ComponentRegion<#ty> })
                .collect()
        } else {
            task_specs.task_types.clone()
        };
        // Build the tuple of all those types
        // note the extraneous, at the end is to make the tuple work even if this is only one element
        let task_types_tuple: TypeTuple = if task_types.is_empty() {
            parse_quote! { () }
        } else {
            parse_quote! { (#(#task_types),*,) }
        };

        let task_types_tuple_sim: TypeTuple = if all_sim_tasks_types.is_empty() {
            parse_quote! { () }
        } else {
            parse_quote! { (#(#all_sim_tasks_types),*,) }
        };

        #[cfg(feature = "macro_debug")]
        eprintln!("[gen instances]");

        // Resolve each background task's thread pool name to its index in
        // `runtime.thread_pools` (matching the slot order the runtime owns the
        // built pools in). Non-background tasks get a placeholder index that is
        // never used.
        let thread_pool_indices: HashMap<&str, usize> = copper_config
            .runtime
            .as_ref()
            .map(|runtime| {
                runtime
                    .thread_pools
                    .iter()
                    .enumerate()
                    .map(|(index, pool)| (pool.id.as_str(), index))
                    .collect()
            })
            .unwrap_or_default();
        for (task_index, pool_name) in task_specs.background_pools.iter().enumerate() {
            if !task_specs.background_flags[task_index] {
                continue;
            }
            // "rt" is the default pool applied to every task running under the
            // parallel-rt engine; a task only deviates from it by setting
            // `background: true` and picking a different pool here. The "rt"
            // pool itself is dedicated to the parallel-rt stage workers, so it
            // is rejected as a per-task override.
            if pool_name == RT_POOL {
                return return_error(format!(
                    "Background task '{}' may not use the reserved '{RT_POOL}' thread pool; it is dedicated to the parallel-rt execution engine.",
                    task_specs.ids[task_index]
                ));
            }
            if !thread_pool_indices.contains_key(pool_name.as_str()) {
                return return_error(format!(
                    "Background task '{}' references undefined thread pool '{}'. Define it under runtime.thread_pools.",
                    task_specs.ids[task_index], pool_name
                ));
            }
        }
        let task_pool_indices: Vec<usize> = task_specs
            .background_pools
            .iter()
            .map(|pool_name| {
                thread_pool_indices
                    .get(pool_name.as_str())
                    .copied()
                    .unwrap_or(0)
            })
            .collect();

        let task_sim_instances_init_code = all_sim_tasks_types
            .iter()
            .enumerate()
            .map(|(index, ty)| {
                let additional_error_info = format!(
                    "Failed to get create instance for {}, instance index {}.",
                    task_specs.type_names[index], index
                );
                let mapping_ref = task_resource_mappings.refs[index].clone();
                let background = task_specs.background_flags[index]
                    && !(sim_mode
                        && task_specs.cutypes[index] == CuTaskType::Source
                        && !task_specs.run_in_sim_flags[index]);
                let inner_task_type = &task_specs.async_inner_task_types[index];
                match task_specs.cutypes[index] {
                    CuTaskType::Source => {
                        if background {
                            let pool_index = task_pool_indices[index];
                            let pool_name = task_specs.background_pools[index].clone();
                            quote! {
                                {
                                    let inner_resources = <<#inner_task_type as CuSrcTask>::Resources<'_> as ResourceBindings>::from_bindings(
                                        resources,
                                        #mapping_ref,
                                    ).map_err(|e| e.add_cause(#additional_error_info))?;
                                    let threadpool = thread_pools
                                        .get(#pool_index)
                                        .and_then(|slot| slot.clone())
                                        .ok_or_else(|| CuError::from(format!(
                                            "Background task at index {} requested thread pool '{}' but it was not provided",
                                            #index, #pool_name,
                                        )))?;
                                    let resources = cu29::cuasynctask::CuAsyncSrcTaskResources {
                                        inner: inner_resources,
                                        threadpool,
                                    };
                                    <#ty as CuSrcTask>::new(all_instances_configs[#index], resources)
                                        .map_err(|e| e.add_cause(#additional_error_info))?
                                }
                            }
                        } else {
                            quote! {
                                {
                                    let resources = <<#ty as CuSrcTask>::Resources<'_> as ResourceBindings>::from_bindings(
                                        resources,
                                        #mapping_ref,
                                    ).map_err(|e| e.add_cause(#additional_error_info))?;
                                    <#ty as CuSrcTask>::new(all_instances_configs[#index], resources)
                                        .map_err(|e| e.add_cause(#additional_error_info))?
                                }
                            }
                        }
                    }
                    CuTaskType::Regular => {
                        if background {
                            let pool_index = task_pool_indices[index];
                            let pool_name = task_specs.background_pools[index].clone();
                            quote! {
                                {
                                    let inner_resources = <<#inner_task_type as CuTask>::Resources<'_> as ResourceBindings>::from_bindings(
                                        resources,
                                        #mapping_ref,
                                    ).map_err(|e| e.add_cause(#additional_error_info))?;
                                    let threadpool = thread_pools
                                        .get(#pool_index)
                                        .and_then(|slot| slot.clone())
                                        .ok_or_else(|| CuError::from(format!(
                                            "Background task at index {} requested thread pool '{}' but it was not provided",
                                            #index, #pool_name,
                                        )))?;
                                    let resources = cu29::cuasynctask::CuAsyncTaskResources {
                                        inner: inner_resources,
                                        threadpool,
                                    };
                                    <#ty as CuTask>::new(all_instances_configs[#index], resources)
                                        .map_err(|e| e.add_cause(#additional_error_info))?
                                }
                            }
                        } else {
                            let regular_trait = task_trait_for_specs(&task_specs, index);
                            quote! {
                                {
                                    let resources = <<#ty as #regular_trait>::Resources<'_> as ResourceBindings>::from_bindings(
                                        resources,
                                        #mapping_ref,
                                    ).map_err(|e| e.add_cause(#additional_error_info))?;
                                    <#ty as #regular_trait>::new(all_instances_configs[#index], resources)
                                        .map_err(|e| e.add_cause(#additional_error_info))?
                                }
                            }
                        }
                    }
                    CuTaskType::Sink => quote! {
                        {
                            let resources = <<#ty as CuSinkTask>::Resources<'_> as ResourceBindings>::from_bindings(
                                resources,
                                #mapping_ref,
                            ).map_err(|e| e.add_cause(#additional_error_info))?;
                            <#ty as CuSinkTask>::new(all_instances_configs[#index], resources)
                                .map_err(|e| e.add_cause(#additional_error_info))?
                        }
                    },
                }
            })
            .collect::<Vec<_>>();

        let task_instances_init_code = task_specs
            .instantiation_types
            .iter()
            .zip(&task_specs.background_flags)
            .enumerate()
            .map(|(index, (task_type, background))| {
                let additional_error_info = format!(
                    "Failed to get create instance for {}, instance index {}.",
                    task_specs.type_names[index], index
                );
                let mapping_ref = task_resource_mappings.refs[index].clone();
                let inner_task_type = &task_specs.async_inner_task_types[index];
                match task_specs.cutypes[index] {
                    CuTaskType::Source => {
                        if *background {
                            let pool_index = task_pool_indices[index];
                            let pool_name = task_specs.background_pools[index].clone();
                            quote! {
                                {
                                    let inner_resources = <<#inner_task_type as CuSrcTask>::Resources<'_> as ResourceBindings>::from_bindings(
                                        resources,
                                        #mapping_ref,
                                    ).map_err(|e| e.add_cause(#additional_error_info))?;
                                    let threadpool = thread_pools
                                        .get(#pool_index)
                                        .and_then(|slot| slot.clone())
                                        .ok_or_else(|| CuError::from(format!(
                                            "Background task at index {} requested thread pool '{}' but it was not provided",
                                            #index, #pool_name,
                                        )))?;
                                    let resources = cu29::cuasynctask::CuAsyncSrcTaskResources {
                                        inner: inner_resources,
                                        threadpool,
                                    };
                                    <#task_type as CuSrcTask>::new(all_instances_configs[#index], resources)
                                        .map_err(|e| e.add_cause(#additional_error_info))?
                                }
                            }
                        } else {
                            quote! {
                                {
                                    let resources = <<#task_type as CuSrcTask>::Resources<'_> as ResourceBindings>::from_bindings(
                                        resources,
                                        #mapping_ref,
                                    ).map_err(|e| e.add_cause(#additional_error_info))?;
                                    <#task_type as CuSrcTask>::new(all_instances_configs[#index], resources)
                                        .map_err(|e| e.add_cause(#additional_error_info))?
                                }
                            }
                        }
                    }
                    CuTaskType::Regular => {
                        if *background {
                            let pool_index = task_pool_indices[index];
                            let pool_name = task_specs.background_pools[index].clone();
                            quote! {
                                {
                                    let inner_resources = <<#inner_task_type as CuTask>::Resources<'_> as ResourceBindings>::from_bindings(
                                        resources,
                                        #mapping_ref,
                                    ).map_err(|e| e.add_cause(#additional_error_info))?;
                                    let threadpool = thread_pools
                                        .get(#pool_index)
                                        .and_then(|slot| slot.clone())
                                        .ok_or_else(|| CuError::from(format!(
                                            "Background task at index {} requested thread pool '{}' but it was not provided",
                                            #index, #pool_name,
                                        )))?;
                                    let resources = cu29::cuasynctask::CuAsyncTaskResources {
                                        inner: inner_resources,
                                        threadpool,
                                    };
                                    <#task_type as CuTask>::new(all_instances_configs[#index], resources)
                                        .map_err(|e| e.add_cause(#additional_error_info))?
                                }
                            }
                        } else {
                            let regular_trait = task_trait_for_specs(&task_specs, index);
                            quote! {
                                {
                                    let resources = <<#task_type as #regular_trait>::Resources<'_> as ResourceBindings>::from_bindings(
                                        resources,
                                        #mapping_ref,
                                    ).map_err(|e| e.add_cause(#additional_error_info))?;
                                    <#task_type as #regular_trait>::new(all_instances_configs[#index], resources)
                                        .map_err(|e| e.add_cause(#additional_error_info))?
                                }
                            }
                        }
                    }
                    CuTaskType::Sink => quote! {
                        {
                            let resources = <<#task_type as CuSinkTask>::Resources<'_> as ResourceBindings>::from_bindings(
                                resources,
                                #mapping_ref,
                            ).map_err(|e| e.add_cause(#additional_error_info))?;
                            <#task_type as CuSinkTask>::new(all_instances_configs[#index], resources)
                                .map_err(|e| e.add_cause(#additional_error_info))?
                        }
                    },
                }
            })
            .collect::<Vec<_>>();
        let task_instances_init_code: Vec<_> = if distributed_selected {
            task_instances_init_code
                .into_iter()
                .map(|instance| quote! { cu29::copperlist::ComponentRegion::new(#instance) })
                .collect()
        } else {
            task_instances_init_code
        };

        let mut keyframe_task_restore_order = Vec::new();
        for unit in &culist_plan.steps {
            let CuExecutionUnit::Step(step) = unit else {
                panic!("Execution loops are not supported in runtime generation");
            };
            let ExecutionEntityKind::Task { task_index } =
                &culist_exec_entities[step.node_id as usize].kind
            else {
                continue;
            };
            if !keyframe_task_restore_order.contains(task_index) {
                keyframe_task_restore_order.push(*task_index);
            }
        }
        if keyframe_task_restore_order.len() != task_specs.task_types.len() {
            return return_error(format!(
                "Keyframe restore order covers {} task steps but mission declares {} tasks",
                keyframe_task_restore_order.len(),
                task_specs.task_types.len()
            ));
        }
        // Generate the code to create instances of the nodes
        // It maps the types to their index
        let (
            task_start_calls,
            task_stop_calls,
            task_preprocess_calls,
            task_postprocess_calls,
        ): (Vec<_>, Vec<_>, Vec<_>, Vec<_>) = itertools::multiunzip(
            (0..task_specs.task_types.len())
            .map(|index| {
                let task_index = int2sliceindex(index as u32);
                let task_enum_name = config_id_to_enum(&task_specs.ids[index]);
                let enum_name = Ident::new(&task_enum_name, Span::call_site());
                (
                    {  // Start calls
                        let monitoring_action = quote! {
                            let decision = self.copper_runtime.monitor.process_error(cu29::monitoring::ComponentId::new(#index), CuComponentState::Start, &error);
                            match decision {
                                Decision::Abort => {
                                    debug!(ctx, "Start: ABORT decision from monitoring. Component '{}' errored out \
                                during start. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                    return Ok(());

                                }
                                Decision::Ignore => {
                                    debug!(ctx, "Start: IGNORE decision from monitoring. Component '{}' errored out \
                                during start. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                }
                                Decision::Shutdown => {
                                    debug!(ctx, "Start: SHUTDOWN decision from monitoring. Component '{}' errored out \
                                during start. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                    return Err(CuError::new_with_cause("Component errored out during start.", error));
                                }
                            }
                        };

                        let call_sim_callback = if sim_mode {
                            quote! {
                                // Ask the sim if this task should be executed or overridden by the sim.
                                let ovr = sim_callback(SimStep::#enum_name(CuTaskCallbackState::Start));

                                let doit = if let SimOverride::Errored(reason) = ovr  {
                                    let error: CuError = reason.into();
                                    #monitoring_action
                                    false
                               }
                               else {
                                    ovr == SimOverride::ExecuteByRuntime
                               };
                            }
                        } else {
                            quote! {
                                let doit = true;  // in normal mode always execute the steps in the runtime.
                            }
                        };


                        let alloc_open = alloc_scope_open_tokens();
                        let alloc_close = alloc_scope_close_tokens(
                            quote! { self.copper_runtime.monitor },
                            quote! { #index },
                            quote! { CuComponentState::Start },
                        );
                        quote! {
                            #call_sim_callback
                            if doit {
                                self.copper_runtime.record_execution_marker(
                                    cu29::monitoring::ExecutionMarker {
                                        component_id: cu29::monitoring::ComponentId::new(#index),
                                        step: CuComponentState::Start,
                                        culistid: None,
                                    }
                                );
                                let task = &mut self.copper_runtime.tasks.#task_index;
                                ctx.set_current_task(#index);
                                #alloc_open
                                let __cu_step_result = task.start(&ctx);
                                #alloc_close
                                if let Err(error) = __cu_step_result {
                                    #monitoring_action
                                }
                            }
                        }
                    },
                    {  // Stop calls
                        let monitoring_action = quote! {
                                    let decision = self.copper_runtime.monitor.process_error(cu29::monitoring::ComponentId::new(#index), CuComponentState::Stop, &error);
                                    match decision {
                                        Decision::Abort => {
                                            debug!(ctx, "Stop: ABORT decision from monitoring. Component '{}' errored out \
                                    during stop. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                            return Ok(());

                                        }
                                        Decision::Ignore => {
                                            debug!(ctx, "Stop: IGNORE decision from monitoring. Component '{}' errored out \
                                    during stop. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                        }
                                        Decision::Shutdown => {
                                            debug!(ctx, "Stop: SHUTDOWN decision from monitoring. Component '{}' errored out \
                                    during stop. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                            return Err(CuError::new_with_cause("Component errored out during stop.", error));
                                        }
                                    }
                            };
                        let call_sim_callback = if sim_mode {
                            quote! {
                                // Ask the sim if this task should be executed or overridden by the sim.
                                let ovr = sim_callback(SimStep::#enum_name(CuTaskCallbackState::Stop));

                                let doit = if let SimOverride::Errored(reason) = ovr  {
                                    let error: CuError = reason.into();
                                    #monitoring_action
                                    false
                               }
                               else {
                                    ovr == SimOverride::ExecuteByRuntime
                               };
                            }
                        } else {
                            quote! {
                                let doit = true;  // in normal mode always execute the steps in the runtime.
                            }
                        };
                        let alloc_open = alloc_scope_open_tokens();
                        let alloc_close = alloc_scope_close_tokens(
                            quote! { self.copper_runtime.monitor },
                            quote! { #index },
                            quote! { CuComponentState::Stop },
                        );
                        quote! {
                            #call_sim_callback
                            if doit {
                                self.copper_runtime.record_execution_marker(
                                    cu29::monitoring::ExecutionMarker {
                                        component_id: cu29::monitoring::ComponentId::new(#index),
                                        step: CuComponentState::Stop,
                                        culistid: None,
                                    }
                                );
                                let task = &mut self.copper_runtime.tasks.#task_index;
                                ctx.set_current_task(#index);
                                #alloc_open
                                let __cu_step_result = task.stop(&ctx);
                                #alloc_close
                                if let Err(error) = __cu_step_result {
                                    #monitoring_action
                                }
                            }
                        }
                    },
                    {  // Preprocess calls
                        let monitoring_action = quote! {
                            let decision = monitor.process_error(cu29::monitoring::ComponentId::new(#index), CuComponentState::Preprocess, &error);
                            match decision {
                                Decision::Abort => {
                                    debug!(ctx, "Preprocess: ABORT decision from monitoring. Component '{}' errored out \
                                during preprocess. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                    return Ok(());

                                }
                                Decision::Ignore => {
                                    debug!(ctx, "Preprocess: IGNORE decision from monitoring. Component '{}' errored out \
                                during preprocess. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                }
                                Decision::Shutdown => {
                                    debug!(ctx, "Preprocess: SHUTDOWN decision from monitoring. Component '{}' errored out \
                                during preprocess. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                    return Err(CuError::new_with_cause("Component errored out during preprocess.", error));
                                }
                            }
                        };
                        let call_sim_callback = if sim_mode {
                            quote! {
                                // Ask the sim if this task should be executed or overridden by the sim.
                                let ovr = sim_callback(SimStep::#enum_name(CuTaskCallbackState::Preprocess));

                                let doit = if let SimOverride::Errored(reason) = ovr  {
                                    let error: CuError = reason.into();
                                    #monitoring_action
                                    false
                                } else {
                                    ovr == SimOverride::ExecuteByRuntime
                                };
                            }
                        } else {
                            quote! {
                                let doit = true;  // in normal mode always execute the steps in the runtime.
                            }
                        };
                        let alloc_open = alloc_scope_open_tokens();
                        let alloc_close = alloc_scope_close_tokens(
                            quote! { monitor },
                            quote! { #index },
                            quote! { CuComponentState::Preprocess },
                        );
                        quote! {
                            #call_sim_callback
                            if doit {
                                execution_probe.record(cu29::monitoring::ExecutionMarker {
                                    component_id: cu29::monitoring::ComponentId::new(#index),
                                    step: CuComponentState::Preprocess,
                                    culistid: None,
                                });
                                ctx.set_current_task(#index);
                                #alloc_open
                                let maybe_error = {
                                    #rt_guard
                                    tasks.#task_index.preprocess(&ctx)
                                };
                                #alloc_close
                                if let Err(error) = maybe_error {
                                    #monitoring_action
                                }
                            }
                        }
                    },
                    {  // Postprocess calls
                        let monitoring_action = quote! {
                            let decision = monitor.process_error(cu29::monitoring::ComponentId::new(#index), CuComponentState::Postprocess, &error);
                            match decision {
                                Decision::Abort => {
                                    debug!(ctx, "Postprocess: ABORT decision from monitoring. Component '{}' errored out \
                                during postprocess. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                    return Ok(());

                                }
                                Decision::Ignore => {
                                    debug!(ctx, "Postprocess: IGNORE decision from monitoring. Component '{}' errored out \
                                during postprocess. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                }
                                Decision::Shutdown => {
                                    debug!(ctx, "Postprocess: SHUTDOWN decision from monitoring. Component '{}' errored out \
                                during postprocess. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#index)));
                                    return Err(CuError::new_with_cause("Component errored out during postprocess.", error));
                                }
                            }
                        };
                        let call_sim_callback = if sim_mode {
                            quote! {
                                // Ask the sim if this task should be executed or overridden by the sim.
                                let ovr = sim_callback(SimStep::#enum_name(CuTaskCallbackState::Postprocess));

                                let doit = if let SimOverride::Errored(reason) = ovr  {
                                    let error: CuError = reason.into();
                                    #monitoring_action
                                    false
                                } else {
                                    ovr == SimOverride::ExecuteByRuntime
                                };
                            }
                        } else {
                            quote! {
                                let doit = true;  // in normal mode always execute the steps in the runtime.
                            }
                        };
                        let alloc_open = alloc_scope_open_tokens();
                        let alloc_close = alloc_scope_close_tokens(
                            quote! { monitor },
                            quote! { #index },
                            quote! { CuComponentState::Postprocess },
                        );
                        quote! {
                            #call_sim_callback
                            if doit {
                                execution_probe.record(cu29::monitoring::ExecutionMarker {
                                    component_id: cu29::monitoring::ComponentId::new(#index),
                                    step: CuComponentState::Postprocess,
                                    culistid: None,
                                });
                                ctx.set_current_task(#index);
                                #alloc_open
                                let maybe_error = {
                                    #rt_guard
                                    tasks.#task_index.postprocess(&ctx)
                                };
                                #alloc_close
                                if let Err(error) = maybe_error {
                                    #monitoring_action
                                }
                            }
                        }
                    }
                )
            })
        );

        let bridge_start_calls: Vec<proc_macro2::TokenStream> = culist_bridge_specs
            .iter()
            .map(|spec| {
                let bridge_index = int2sliceindex(spec.tuple_index as u32);
                let monitor_index = syn::Index::from(
                    spec.monitor_index
                        .expect("Bridge missing monitor index for start"),
                );
                let enum_ident = Ident::new(
                    &config_id_to_enum(&format!("{}_bridge", spec.id)),
                    Span::call_site(),
                );
                let call_sim = if sim_mode {
                    quote! {
                        let doit = {
                            let state = SimStep::#enum_ident(cu29::simulation::CuBridgeLifecycleState::Start);
                            let ovr = sim_callback(state);
                            if let SimOverride::Errored(reason) = ovr {
                                let error: CuError = reason.into();
                                let decision = self.copper_runtime.monitor.process_error(cu29::monitoring::ComponentId::new(#monitor_index), CuComponentState::Start, &error);
                                match decision {
                                    Decision::Abort => { debug!(ctx, "Start: ABORT decision from monitoring. Component '{}' errored out during start. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); return Ok(()); }
                                    Decision::Ignore => { debug!(ctx, "Start: IGNORE decision from monitoring. Component '{}' errored out during start. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); false }
                                    Decision::Shutdown => { debug!(ctx, "Start: SHUTDOWN decision from monitoring. Component '{}' errored out during start. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); return Err(CuError::new_with_cause("Component errored out during start.", error)); }
                                }
                            } else {
                                ovr == SimOverride::ExecuteByRuntime
                            }
                        };
                    }
                } else {
                    quote! { let doit = true; }
                };
                let alloc_open = alloc_scope_open_tokens();
                let alloc_close = alloc_scope_close_tokens(
                    quote! { self.copper_runtime.monitor },
                    quote! { #monitor_index },
                    quote! { CuComponentState::Start },
                );
                quote! {
                    {
                        #call_sim
                        if !doit { return Ok(()); }
                        self.copper_runtime.record_execution_marker(
                            cu29::monitoring::ExecutionMarker {
                                component_id: cu29::monitoring::ComponentId::new(#monitor_index),
                                step: CuComponentState::Start,
                                culistid: None,
                            }
                        );
                        ctx.set_current_component(#monitor_index);
                        ctx.clear_current_task();
                        let bridge = &mut self.copper_runtime.bridges.#bridge_index;
                        #alloc_open
                        let __cu_step_result = bridge.start(&ctx);
                        #alloc_close
                        if let Err(error) = __cu_step_result {
                            let decision = self.copper_runtime.monitor.process_error(cu29::monitoring::ComponentId::new(#monitor_index), CuComponentState::Start, &error);
                            match decision {
                                Decision::Abort => {
                                    debug!(ctx, "Start: ABORT decision from monitoring. Component '{}' errored out during start. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                    return Ok(());
                                }
                                Decision::Ignore => {
                                    debug!(ctx, "Start: IGNORE decision from monitoring. Component '{}' errored out during start. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                }
                                Decision::Shutdown => {
                                    debug!(ctx, "Start: SHUTDOWN decision from monitoring. Component '{}' errored out during start. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                    return Err(CuError::new_with_cause("Component errored out during start.", error));
                                }
                            }
                        }
                    }
                }
            })
            .collect();

        let bridge_stop_calls: Vec<proc_macro2::TokenStream> = culist_bridge_specs
            .iter()
            .map(|spec| {
                let bridge_index = int2sliceindex(spec.tuple_index as u32);
                let monitor_index = syn::Index::from(
                    spec.monitor_index
                        .expect("Bridge missing monitor index for stop"),
                );
                let enum_ident = Ident::new(
                    &config_id_to_enum(&format!("{}_bridge", spec.id)),
                    Span::call_site(),
                );
                let call_sim = if sim_mode {
                    quote! {
                        let doit = {
                            let state = SimStep::#enum_ident(cu29::simulation::CuBridgeLifecycleState::Stop);
                            let ovr = sim_callback(state);
                            if let SimOverride::Errored(reason) = ovr {
                                let error: CuError = reason.into();
                                let decision = self.copper_runtime.monitor.process_error(cu29::monitoring::ComponentId::new(#monitor_index), CuComponentState::Stop, &error);
                                match decision {
                                    Decision::Abort => { debug!(ctx, "Stop: ABORT decision from monitoring. Component '{}' errored out during stop. Aborting all the other stops.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); return Ok(()); }
                                    Decision::Ignore => { debug!(ctx, "Stop: IGNORE decision from monitoring. Component '{}' errored out during stop. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); false }
                                    Decision::Shutdown => { debug!(ctx, "Stop: SHUTDOWN decision from monitoring. Component '{}' errored out during stop. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); return Err(CuError::new_with_cause("Component errored out during stop.", error)); }
                                }
                            } else {
                                ovr == SimOverride::ExecuteByRuntime
                            }
                        };
                    }
                } else {
                    quote! { let doit = true; }
                };
                let alloc_open = alloc_scope_open_tokens();
                let alloc_close = alloc_scope_close_tokens(
                    quote! { self.copper_runtime.monitor },
                    quote! { #monitor_index },
                    quote! { CuComponentState::Stop },
                );
                quote! {
                    {
                        #call_sim
                        if !doit { return Ok(()); }
                        self.copper_runtime.record_execution_marker(
                            cu29::monitoring::ExecutionMarker {
                                component_id: cu29::monitoring::ComponentId::new(#monitor_index),
                                step: CuComponentState::Stop,
                                culistid: None,
                            }
                        );
                        ctx.set_current_component(#monitor_index);
                        ctx.clear_current_task();
                        let bridge = &mut self.copper_runtime.bridges.#bridge_index;
                        #alloc_open
                        let __cu_step_result = bridge.stop(&ctx);
                        #alloc_close
                        if let Err(error) = __cu_step_result {
                            let decision = self.copper_runtime.monitor.process_error(cu29::monitoring::ComponentId::new(#monitor_index), CuComponentState::Stop, &error);
                            match decision {
                                Decision::Abort => {
                                    debug!(ctx, "Stop: ABORT decision from monitoring. Component '{}' errored out during stop. Aborting all the other stops.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                    return Ok(());
                                }
                                Decision::Ignore => {
                                    debug!(ctx, "Stop: IGNORE decision from monitoring. Component '{}' errored out during stop. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                }
                                Decision::Shutdown => {
                                    debug!(ctx, "Stop: SHUTDOWN decision from monitoring. Component '{}' errored out during stop. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                    return Err(CuError::new_with_cause("Component errored out during stop.", error));
                                }
                            }
                        }
                    }
                }
            })
            .collect();

        let bridge_preprocess_calls: Vec<proc_macro2::TokenStream> = culist_bridge_specs
            .iter()
            .map(|spec| {
                let bridge_index = int2sliceindex(spec.tuple_index as u32);
                let monitor_index = syn::Index::from(
                    spec.monitor_index
                        .expect("Bridge missing monitor index for preprocess"),
                );
                let enum_ident = Ident::new(
                    &config_id_to_enum(&format!("{}_bridge", spec.id)),
                    Span::call_site(),
                );
                let call_sim = if sim_mode {
                    quote! {
                        let doit = {
                            let state = SimStep::#enum_ident(cu29::simulation::CuBridgeLifecycleState::Preprocess);
                            let ovr = sim_callback(state);
                            if let SimOverride::Errored(reason) = ovr {
                                let error: CuError = reason.into();
                                let decision = monitor.process_error(cu29::monitoring::ComponentId::new(#monitor_index), CuComponentState::Preprocess, &error);
                                match decision {
                                    Decision::Abort => { debug!(ctx, "Preprocess: ABORT decision from monitoring. Component '{}' errored out during preprocess. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); return Ok(()); }
                                    Decision::Ignore => { debug!(ctx, "Preprocess: IGNORE decision from monitoring. Component '{}' errored out during preprocess. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); false }
                                    Decision::Shutdown => { debug!(ctx, "Preprocess: SHUTDOWN decision from monitoring. Component '{}' errored out during preprocess. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); return Err(CuError::new_with_cause("Component errored out during preprocess.", error)); }
                                }
                            } else {
                                ovr == SimOverride::ExecuteByRuntime
                            }
                        };
                    }
                } else {
                    quote! { let doit = true; }
                };
                let alloc_open = alloc_scope_open_tokens();
                let alloc_close = alloc_scope_close_tokens(
                    quote! { monitor },
                    quote! { #monitor_index },
                    quote! { CuComponentState::Preprocess },
                );
                quote! {
                    {
                        #call_sim
                        if doit {
                            ctx.set_current_component(#monitor_index);
                            ctx.clear_current_task();
                            let bridge = &mut __cu_bridges.#bridge_index;
                            execution_probe.record(cu29::monitoring::ExecutionMarker {
                                component_id: cu29::monitoring::ComponentId::new(#monitor_index),
                                step: CuComponentState::Preprocess,
                                culistid: None,
                            });
                            #alloc_open
                            let maybe_error = {
                                #rt_guard
                                bridge.preprocess(&ctx)
                            };
                            #alloc_close
                            if let Err(error) = maybe_error {
                                let decision = monitor.process_error(cu29::monitoring::ComponentId::new(#monitor_index), CuComponentState::Preprocess, &error);
                                match decision {
                                    Decision::Abort => {
                                        debug!(ctx, "Preprocess: ABORT decision from monitoring. Component '{}' errored out during preprocess. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                        return Ok(());
                                    }
                                    Decision::Ignore => {
                                        debug!(ctx, "Preprocess: IGNORE decision from monitoring. Component '{}' errored out during preprocess. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                    }
                                    Decision::Shutdown => {
                                        debug!(ctx, "Preprocess: SHUTDOWN decision from monitoring. Component '{}' errored out during preprocess. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                        return Err(CuError::new_with_cause("Component errored out during preprocess.", error));
                                    }
                                }
                            }
                        }
                    }
                }
            })
            .collect();

        let bridge_postprocess_calls: Vec<proc_macro2::TokenStream> = culist_bridge_specs
            .iter()
            .map(|spec| {
                let freeze_bridge = keyframe_freeze_bridge_tokens(keyframe_logging_enabled);
                let bridge_index = int2sliceindex(spec.tuple_index as u32);
                let monitor_index = syn::Index::from(
                    spec.monitor_index
                        .expect("Bridge missing monitor index for postprocess"),
                );
                let enum_ident = Ident::new(
                    &config_id_to_enum(&format!("{}_bridge", spec.id)),
                    Span::call_site(),
                );
                let call_sim = if sim_mode {
                    quote! {
                        let doit = {
                            let state = SimStep::#enum_ident(cu29::simulation::CuBridgeLifecycleState::Postprocess);
                            let ovr = sim_callback(state);
                            if let SimOverride::Errored(reason) = ovr {
                                let error: CuError = reason.into();
                                let decision = monitor.process_error(cu29::monitoring::ComponentId::new(#monitor_index), CuComponentState::Postprocess, &error);
                                match decision {
                                    Decision::Abort => { debug!(ctx, "Postprocess: ABORT decision from monitoring. Component '{}' errored out during postprocess. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); return Ok(()); }
                                    Decision::Ignore => { debug!(ctx, "Postprocess: IGNORE decision from monitoring. Component '{}' errored out during postprocess. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); false }
                                    Decision::Shutdown => { debug!(ctx, "Postprocess: SHUTDOWN decision from monitoring. Component '{}' errored out during postprocess. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index))); return Err(CuError::new_with_cause("Component errored out during postprocess.", error)); }
                                }
                            } else {
                                ovr == SimOverride::ExecuteByRuntime
                            }
                        };
                    }
                } else {
                    quote! { let doit = true; }
                };
                let alloc_open = alloc_scope_open_tokens();
                let alloc_close = alloc_scope_close_tokens(
                    quote! { monitor },
                    quote! { #monitor_index },
                    quote! { CuComponentState::Postprocess },
                );
                quote! {
                    {
                        #call_sim
                        if doit {
                            ctx.set_current_component(#monitor_index);
                            ctx.clear_current_task();
                            let bridge = &mut __cu_bridges.#bridge_index;
                            #freeze_bridge
                            execution_probe.record(cu29::monitoring::ExecutionMarker {
                                component_id: cu29::monitoring::ComponentId::new(#monitor_index),
                                step: CuComponentState::Postprocess,
                                culistid: Some(clid),
                            });
                            #alloc_open
                            let maybe_error = {
                                #rt_guard
                                bridge.postprocess(&ctx)
                            };
                            #alloc_close
                            if let Err(error) = maybe_error {
                                let decision = monitor.process_error(cu29::monitoring::ComponentId::new(#monitor_index), CuComponentState::Postprocess, &error);
                                match decision {
                                    Decision::Abort => {
                                        debug!(ctx, "Postprocess: ABORT decision from monitoring. Component '{}' errored out during postprocess. Aborting all the other starts.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                        return Ok(());
                                    }
                                    Decision::Ignore => {
                                        debug!(ctx, "Postprocess: IGNORE decision from monitoring. Component '{}' errored out during postprocess. The runtime will continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                    }
                                    Decision::Shutdown => {
                                        debug!(ctx, "Postprocess: SHUTDOWN decision from monitoring. Component '{}' errored out during postprocess. The runtime cannot continue.", #mission_mod::monitor_component_label(cu29::monitoring::ComponentId::new(#monitor_index)));
                                        return Err(CuError::new_with_cause("Component errored out during postprocess.", error));
                                    }
                                }
                            }
                        }
                    }
                }
            })
            .collect();

        let mut start_calls = bridge_start_calls;
        start_calls.extend(task_start_calls);
        let mut stop_calls = task_stop_calls;
        stop_calls.extend(bridge_stop_calls);
        let hook_task_ids = task_specs.ids.iter().map(String::as_str);
        let hook_bridge_ids = culist_bridge_specs.iter().map(|b|b.id.as_str());
        let migration_lifecycle = missions::lifecycle(
            &live_ids, mission,
            hook_bridge_ids.clone().chain(hook_task_ids.clone()).zip(&mut start_calls),
            hook_task_ids.chain(hook_bridge_ids).zip(&mut stop_calls),
            sim_mode,
        );
        let mut preprocess_calls = bridge_preprocess_calls;
        preprocess_calls.extend(task_preprocess_calls);
        let mut postprocess_calls = task_postprocess_calls;
        postprocess_calls.extend(bridge_postprocess_calls);
        let parallel_rt_run_supported = std && parallel_rt_enabled && distributed_selected;

        let mut output_pack_sizes = collect_output_pack_sizes(&culist_plan);
        output_pack_sizes.extend(core::iter::repeat_n(1, culist_schedule.shared.len()));
        let runtime_plan_code_and_logging: Vec<(
            proc_macro2::TokenStream,
            proc_macro2::TokenStream,
        )> = culist_plan
            .steps
            .iter()
            .enumerate()
            .map(|(step_index, unit)| match unit {
                CuExecutionUnit::Step(step) => {
                    #[cfg(feature = "macro_debug")]
                    eprintln!(
                        "{} -> {} as {:?}/{:?}. task_id: {} Input={:?}, Output={:?}",
                        step.node.get_id(),
                        step.node.get_type(),
                        step.task_type,
                        step.phase,
                        step.node_id,
                        step.input_msg_indices_types,
                        step.output_msg_pack
                    );

                    let delayed = step.output_msg_pack.as_ref()
                        .is_some_and(|pack| culist_schedule.direct_deliveries.contains_key(&pack.culist_index) || culist_schedule.shared.iter().any(|r|r.source==pack.culist_index));
                    let generated = match &culist_exec_entities[step.node_id as usize].kind {
                        ExecutionEntityKind::Task { task_index } => {
                            let step_ctx = StepGenerationContext::new(
                                &output_pack_sizes,
                                &task_input_layouts,
                                mission.as_str(),
                                sim_mode,
                                keyframe_logging_enabled,
                                &mission_mod,
                                ParallelLifecyclePlacement::default(),
                                delayed,
                            );
                            let task_instance = {
                                let node_index = int2sliceindex(*task_index as u32);
                                quote! { tasks.#node_index }
                            };
                            match step.phase {
                                CuStepPhase::Whole => generate_task_execution_tokens(
                                    step,
                                    *task_index,
                                    &task_specs,
                                    &runtime_task_types[*task_index],
                                    step_ctx,
                                    TaskExecutionTokens::new(quote! {}, task_instance),
                                ),
                                CuStepPhase::AnytimeBase => generate_anytime_base_block(
                                    step,
                                    *task_index,
                                    &task_specs,
                                    &step_ctx,
                                    &task_instance,
                                ),
                                CuStepPhase::AnytimeRefine => {
                                    let ordinal = anytime_refine_ordinals[step_index]
                                        .expect("refine step without a precomputed ordinal");
                                    let total = anytime_refine_totals[&step.node_id];
                                    (
                                        generate_anytime_refine_block(
                                            step,
                                            *task_index,
                                            &task_specs,
                                            &step_ctx,
                                            &task_instance,
                                            ordinal,
                                            total,
                                        ),
                                        quote! {},
                                    )
                                }
                            }
                        }
                        ExecutionEntityKind::BridgeRx {
                            bridge_index,
                            channel_index,
                        } => {
                            let spec = &culist_bridge_specs[*bridge_index];
                            generate_bridge_rx_execution_tokens(
                                step,
                                spec,
                                *channel_index,
                                StepGenerationContext::new(
                                    &output_pack_sizes,
                                    &task_input_layouts,
                                    mission.as_str(),
                                    sim_mode,
                                    keyframe_logging_enabled,
                                    &mission_mod,
                                    ParallelLifecyclePlacement::default(),
                                    delayed,
                                ),
                                {
                                    let bridge_tuple_index =
                                        int2sliceindex(spec.tuple_index as u32);
                                    quote! { let bridge = &mut __cu_bridges.#bridge_tuple_index; }
                                },
                            )
                        }
                        ExecutionEntityKind::BridgeTx {
                            bridge_index,
                            channel_index,
                        } => {
                            let spec = &culist_bridge_specs[*bridge_index];
                            generate_bridge_tx_execution_tokens(
                                step,
                                spec,
                                *channel_index,
                                StepGenerationContext::new(
                                    &output_pack_sizes,
                                    &task_input_layouts,
                                    mission.as_str(),
                                    sim_mode,
                                    keyframe_logging_enabled,
                                    &mission_mod,
                                    ParallelLifecyclePlacement::default(),
                                    delayed,
                                ),
                                {
                                    let bridge_tuple_index =
                                        int2sliceindex(spec.tuple_index as u32);
                                    quote! { let bridge = &mut __cu_bridges.#bridge_tuple_index; }
                                },
                            )
                        }
                    };
                    bind_direct_delivery(step, &culist_schedule, generated, false)
                }
                CuExecutionUnit::Loop(_) => {
                    panic!("Execution loops are not supported in runtime generation");
                }
            })
            .collect();
        let parallel_lifecycle_placements = if parallel_rt_run_supported {
            Some(build_parallel_lifecycle_placements(
                &culist_plan,
                &culist_exec_entities,
            ))
        } else {
            None
        };
        // A sim runtime does not execute parallel-rt, but it must decode the component
        // frames in the execution-wave order used by the matching recording runtime.
        let restore_parallel_placements = (std && parallel_rt_enabled && distributed_selected)
            .then(|| build_parallel_lifecycle_placements(&culist_plan, &culist_exec_entities));
        let mut keyframe_restore_order = Vec::<ParallelLifecycleKey>::new();
        if let Some(placements) = restore_parallel_placements.as_ref() {
            for (step_index, unit) in culist_plan.steps.iter().enumerate() {
                let CuExecutionUnit::Step(step) = unit else {
                    panic!("Execution loops are not supported in runtime generation");
                };
                match &culist_exec_entities[step.node_id as usize].kind {
                    ExecutionEntityKind::Task { task_index } => {
                        if step.phase != CuStepPhase::AnytimeRefine
                            && !keyframe_restore_order
                                .contains(&ParallelLifecycleKey::Task(*task_index))
                        {
                            keyframe_restore_order.push(ParallelLifecycleKey::Task(*task_index));
                        }
                    }
                    ExecutionEntityKind::BridgeRx { bridge_index, .. }
                    | ExecutionEntityKind::BridgeTx { bridge_index, .. } => {
                        if placements[step_index].postprocess {
                            keyframe_restore_order
                                .push(ParallelLifecycleKey::Bridge(*bridge_index));
                        }
                    }
                }
            }
        } else {
            keyframe_restore_order.extend(
                keyframe_task_restore_order
                    .iter()
                    .copied()
                    .map(ParallelLifecycleKey::Task),
            );
            keyframe_restore_order
                .extend((0..culist_bridge_specs.len()).map(ParallelLifecycleKey::Bridge));
        }
        let keyframe_restore_code: Vec<proc_macro2::TokenStream> = keyframe_restore_order
            .iter()
            .map(|component| match component {
                ParallelLifecycleKey::Task(index) => {
                    let task_tuple_index = syn::Index::from(*index);
                    let skip_substituted = sim_mode
                        && task_specs.cutypes[*index] != CuTaskType::Regular
                        && !task_specs.run_in_sim_flags[*index];
                    if skip_substituted || task_specs.stateless_flags[*index] {
                        quote! {
                            let _ = frames.next_frame()?;
                        }
                    } else {
                        quote! {
                            let frame = frames.next_frame()?;
                            cu29::curuntime::thaw_keyframe_component(
                                &mut tasks.#task_tuple_index,
                                frame,
                            )?;
                        }
                    }
                }
                ParallelLifecycleKey::Bridge(index) => {
                    let bridge_tuple_index = syn::Index::from(*index);
                    if sim_mode && !culist_bridge_specs[*index].run_in_sim {
                        quote! {
                            let _ = frames.next_frame()?;
                        }
                    } else {
                        quote! {
                            let frame = frames.next_frame()?;
                            cu29::curuntime::thaw_keyframe_component(
                                &mut __cu_bridges.#bridge_tuple_index,
                                frame,
                            )?;
                        }
                    }
                }
            })
            .collect();
        let keyframe_preallocation_code: Vec<proc_macro2::TokenStream> = keyframe_restore_order
            .iter()
            .map(|component| match component {
                ParallelLifecycleKey::Task(index) => {
                    let task_tuple_index = syn::Index::from(*index);
                    let keyframe_state = if task_specs.stateless_flags[*index] {
                        quote! { cu29::cutask::CuStatelessTaskState }
                    } else {
                        quote! { tasks.#task_tuple_index }
                    };
                    quote! {
                        kf_manager.include_capture_capacity(&#keyframe_state)?;
                    }
                }
                ParallelLifecycleKey::Bridge(index) => {
                    let bridge_tuple_index = syn::Index::from(*index);
                    quote! {
                        kf_manager.include_capture_capacity(&__cu_bridges.#bridge_tuple_index)?;
                    }
                }
            })
            .collect();
        let runtime_plan_parallel_code_and_logging: Option<
            Vec<(proc_macro2::TokenStream, proc_macro2::TokenStream)>,
        > = if parallel_rt_run_supported {
            Some(
                culist_plan
                    .steps
                    .iter()
                    .enumerate()
                    .filter_map(|(step_index, unit)| match unit {
                        CuExecutionUnit::Step(step) => {
                            let generated = match &culist_exec_entities
                            [step.node_id as usize]
                            .kind
                        {
                            ExecutionEntityKind::Task { task_index } => {
                                let task_index_ts = int2sliceindex(*task_index as u32);
                                // Pipeline keeps an anytime base and every
                                // refine quantum contiguously, so the whole job
                                // stays on the same lane. Refine steps therefore
                                // emit no lane of their own.
                                if step.phase == CuStepPhase::AnytimeRefine {
                                    return None;
                                }
                                if step.phase == CuStepPhase::AnytimeBase {
                                    let step_ctx = StepGenerationContext::new(
                                        &output_pack_sizes,
                                        &task_input_layouts,
                                        mission.as_str(),
                                        false,
                                        keyframe_logging_enabled,
                                        &mission_mod,
                                        ParallelLifecyclePlacement::default(),
                                        true,
                                    );
                                    let task_instance = quote! { (*task) };
                                    let (base_block, logging) = generate_anytime_base_block(
                                        step,
                                        *task_index,
                                        &task_specs,
                                        &step_ctx,
                                        &task_instance,
                                    );
                                    let total = anytime_refine_totals[&step.node_id];
                                    let refine_blocks: Vec<proc_macro2::TokenStream> = (1..=total)
                                        .map(|ordinal| {
                                            generate_anytime_refine_block(
                                                step,
                                                *task_index,
                                                &task_specs,
                                                &step_ctx,
                                                &task_instance,
                                                ordinal,
                                                total,
                                            )
                                        })
                                        .collect();
                                    let (parallel_pre, parallel_post) = parallel_task_lifecycle_tokens(
                                        task_trait_for_specs(&task_specs, *task_index),
                                        &task_specs.task_types[*task_index],
                                        task_specs.stateless_flags[*task_index],
                                        *task_index,
                                        &mission_mod,
                                        &task_instance,
                                        parallel_lifecycle_placements
                                            .as_ref()
                                            .expect("parallel lifecycle placements missing")[step_index],
                                    );
                                    let job_local = anytime_job_local_tokens(&task_specs, *task_index);
                                    let body = quote! {
                                        let task = unsafe { step_rt.task_ptrs.#task_index_ts.as_mut() };
                                        #parallel_pre
                                        #job_local
                                        #base_block
                                        #(#refine_blocks)*
                                        #parallel_post
                                    };
                                    return Some(bind_direct_delivery(step, &culist_schedule, (wrap_process_step_tokens(true, body), logging), true));
                                }
                                let task_access = if task_specs.stateless_flags[*task_index] {
                                    quote! { let task = unsafe { step_rt.task_ptrs.#task_index_ts.as_ref() }; }
                                } else {
                                    quote! { let task = unsafe { step_rt.task_ptrs.#task_index_ts.as_mut() }; }
                                };
                                Some(generate_task_execution_tokens(
                                    step,
                                    *task_index,
                                    &task_specs,
                                    &task_specs.task_types[*task_index],
                                    StepGenerationContext::new(
                                        &output_pack_sizes,
                                        &task_input_layouts,
                                        mission.as_str(),
                                        false,
                                        keyframe_logging_enabled,
                                        &mission_mod,
                                        parallel_lifecycle_placements
                                            .as_ref()
                                            .expect("parallel lifecycle placements missing")[step_index],
                                        true,
                                    ),
                                    TaskExecutionTokens::new(quote! {
                                        #task_access
                                    }, quote! { (*task) }),
                                ))
                            }
                            ExecutionEntityKind::BridgeRx {
                                bridge_index,
                                channel_index,
                            } => {
                                let spec = &culist_bridge_specs[*bridge_index];
                                let bridge_index_ts = int2sliceindex(spec.tuple_index as u32);
                                Some(generate_bridge_rx_execution_tokens(
                                    step,
                                    spec,
                                    *channel_index,
                                    StepGenerationContext::new(
                                        &output_pack_sizes,
                                        &task_input_layouts,
                                        mission.as_str(),
                                        false,
                                        keyframe_logging_enabled,
                                        &mission_mod,
                                        parallel_lifecycle_placements
                                            .as_ref()
                                            .expect("parallel lifecycle placements missing")
                                            [step_index],
                                        true,
                                    ),
                                    quote! {
                                        let bridge = unsafe { step_rt.bridge_ptrs.#bridge_index_ts.as_mut() };
                                    },
                                ))
                            }
                            ExecutionEntityKind::BridgeTx {
                                bridge_index,
                                channel_index,
                            } => {
                                let spec = &culist_bridge_specs[*bridge_index];
                                let bridge_index_ts = int2sliceindex(spec.tuple_index as u32);
                                Some(generate_bridge_tx_execution_tokens(
                                    step,
                                    spec,
                                    *channel_index,
                                    StepGenerationContext::new(
                                        &output_pack_sizes,
                                        &task_input_layouts,
                                        mission.as_str(),
                                        false,
                                        keyframe_logging_enabled,
                                        &mission_mod,
                                        parallel_lifecycle_placements
                                            .as_ref()
                                            .expect("parallel lifecycle placements missing")[step_index],
                                        true,
                                    ),
                                    quote! {
                                        let bridge = unsafe { step_rt.bridge_ptrs.#bridge_index_ts.as_mut() };
                                    },
                                ))
                            }
                        };
                        generated.map(|tokens| bind_direct_delivery(step, &culist_schedule, tokens, true))
                        }
                        CuExecutionUnit::Loop(_) => {
                            panic!("Execution loops are not supported in runtime generation");
                        }
                    })
                    .collect(),
            )
        } else {
            None
        };

        let sim_support = if sim_mode {
            Some(gen_sim_support(
                !transitions.is_empty(),
                culist_schedule.reservation_horizon > 0,
                &culist_plan,
                &culist_exec_entities,
                &culist_bridge_specs,
            ))
        } else {
            None
        };

        let recorded_replay_support = if sim_mode {
            Some(gen_recorded_replay_support(
                &culist_schedule,
                &culist_plan,
                &culist_exec_entities,
                &culist_bridge_specs,
            ))
        } else {
            None
        };

        let (run_one_iteration, start_all_tasks, stop_all_tasks, run) = if sim_mode {
            (
                quote! {
                    #[allow(deprecated)] // implements the deprecated raw trait method
                    fn run_one_iteration(&mut self, sim_callback: &mut impl FnMut(SimStep) -> SimOverride) -> CuResult<()>
                },
                quote! {
                    #[allow(deprecated)] // implements the deprecated raw trait method
                    fn start_all_tasks(&mut self, sim_callback: &mut impl FnMut(SimStep) -> SimOverride) -> CuResult<()>
                },
                quote! {
                    #[allow(deprecated)] // implements the deprecated raw trait method
                    fn stop_all_tasks(&mut self, sim_callback: &mut impl FnMut(SimStep) -> SimOverride) -> CuResult<()>
                },
                quote! {
                    #[allow(deprecated)] // implements the deprecated raw trait method
                    fn run(&mut self, sim_callback: &mut impl FnMut(SimStep) -> SimOverride) -> CuResult<()>
                },
            )
        } else {
            (
                quote! {
                    #[allow(deprecated)] // implements the deprecated raw trait method
                    fn run_one_iteration(&mut self) -> CuResult<()>
                },
                quote! {
                    #[allow(deprecated)] // implements the deprecated raw trait method
                    fn start_all_tasks(&mut self) -> CuResult<()>
                },
                quote! {
                    #[allow(deprecated)] // implements the deprecated raw trait method
                    fn stop_all_tasks(&mut self) -> CuResult<()>
                },
                quote! {
                    #[allow(deprecated)] // implements the deprecated raw trait method
                    fn run(&mut self) -> CuResult<()>
                },
            )
        };

        let sim_callback_arg = if sim_mode {
            Some(quote!(sim_callback))
        } else {
            None
        };

        let app_trait = if sim_mode {
            quote!(CuSimApplication)
        } else {
            quote!(CuApplication)
        };

        let static_task_configs = cfg!(feature = "static-config").then(|| {
            let nodes = graph.get_all_nodes();
            let count = nodes.len();
            let indices = 0..count;
            let configs = nodes
                .into_iter()
                .map(|(_, n)| static_config::component(n.get_instance_config()));
            quote! {
                static TASK_CONFIG_VALUES: [Option<ComponentConfig>; #count] = [#(#configs),*];
                pub(super) static TASK_CONFIGS: &[Option<&ComponentConfig>] = &[#(TASK_CONFIG_VALUES[#indices].as_ref()),*];
            }
        });
        let sim_callback_on_new_calls = task_specs.ids.iter().enumerate().map(|(i, id)| {
            let enum_name = config_id_to_enum(id);
            let enum_ident = Ident::new(&enum_name, Span::call_site());
            quote! {
                // the answer is ignored, we have to instantiate the tasks anyway.
                sim_callback(SimStep::#enum_ident(CuTaskCallbackState::New(all_instances_configs[#i].cloned())));
            }
        });

        let sim_callback_on_new_bridges = culist_bridge_specs.iter().map(|spec| {
            let enum_ident = Ident::new(
                &config_id_to_enum(&format!("{}_bridge", spec.id)),
                Span::call_site(),
            );
            let cfg_index = syn::Index::from(spec.config_index);
            let bridge_params = if static_config {
                static_config::component(copper_config.bridges[spec.config_index].config.as_ref())
            } else {
                quote!(config.bridges[#cfg_index].config.clone())
            };
            quote! {
                sim_callback(SimStep::#enum_ident(
                    cu29::simulation::CuBridgeLifecycleState::New(#bridge_params)
                ));
            }
        });

        let static_task_config_arg = static_config.then(|| quote!(#mission_mod::TASK_CONFIGS,));
        let sim_configs = if static_config {
            quote!(let all_instances_configs = #mission_mod::TASK_CONFIGS;)
        } else {
            quote!(let all_instances_configs = config.get_all_instances_configs(Some(#mission));)
        };
        let sim_callback_on_new = if sim_mode {
            Some(quote! {
                #sim_configs
                #(#sim_callback_on_new_calls)*
                #(#sim_callback_on_new_bridges)*
            })
        } else {
            None
        };

        let anytime_job_locals = build_anytime_job_locals(&task_specs);
        let anytime_policy_defs = build_anytime_policy_defs(&task_specs);
        let (runtime_plan_code, preprocess_logging_calls): (Vec<_>, Vec<_>) =
            itertools::multiunzip(runtime_plan_code_and_logging);
        let process_step_tasks_type = if sim_mode {
            quote!(CuSimTasks)
        } else {
            quote!(CuTasks)
        };
        let parallel_keyframe_component_indices: Vec<usize> = culist_plan
            .steps
            .iter()
            .filter_map(|unit| {
                let CuExecutionUnit::Step(step) = unit else {
                    panic!("Execution loops are not supported in runtime generation");
                };
                if step.phase == CuStepPhase::AnytimeRefine {
                    return None;
                }
                let component = match &culist_exec_entities[step.node_id as usize].kind {
                    ExecutionEntityKind::Task { task_index } => {
                        ParallelLifecycleKey::Task(*task_index)
                    }
                    ExecutionEntityKind::BridgeRx { bridge_index, .. }
                    | ExecutionEntityKind::BridgeTx { bridge_index, .. } => {
                        ParallelLifecycleKey::Bridge(*bridge_index)
                    }
                };
                Some(
                    keyframe_restore_order
                        .iter()
                        .position(|candidate| *candidate == component)
                        .expect("parallel keyframe component missing from restore order"),
                )
            })
            .collect();
        let (worker_reads,worker_writes) = delivery::access_arms(&culist_schedule.shared,true);
        let (serial_reads,serial_writes) = delivery::access_arms(&culist_schedule.shared,false);
        let future_output_arm = (culist_schedule.reservation_horizon > 0).then(|| quote! {
            (future $offset:expr, $field:tt $(.$port:tt)?, $use_field:expr) => {
                // SAFETY: the planner assigns the destination port to this writer
                // and orders consumer reads after this step's progress publication.
                match $use_field {
                    publish => unsafe { cu29::arena::with_future_field::<_, _, _, #copperlist_count_tokens>(
                        step_rt.culist, clid, $offset,
                        |msgs| core::ptr::addr_of_mut!((*msgs).0.$field.value $(.$port)?),
                        publish,
                    ) }
                }
            };
        });
        let (parallel_process_step_idents, parallel_process_step_fn_defs): (
            Vec<Ident>,
            Vec<proc_macro2::TokenStream>,
        ) = if let Some(runtime_plan_parallel_code_and_logging) =
            &runtime_plan_parallel_code_and_logging
        {
            let (runtime_plan_parallel_step_code, _): (Vec<_>, Vec<_>) =
                itertools::multiunzip(runtime_plan_parallel_code_and_logging.clone());
            let parallel_process_step_idents: Vec<Ident> = (0..runtime_plan_parallel_step_code
                .len())
                .map(|index| format_ident!("__cu_parallel_process_step_{index}"))
                .collect();
            let parallel_process_step_fn_defs: Vec<proc_macro2::TokenStream> =
                parallel_process_step_idents
                    .iter()
                    .zip(runtime_plan_parallel_step_code.iter())
                    .zip(parallel_keyframe_component_indices.iter())
                    .map(|((step_ident, step_code), component)| {
                        let keyframe_local = keyframe_logging_enabled.then(|| {
                            quote! {
                                let kf_manager = ParallelKeyFrameAccessor::new(
                                    step_rt.keyframe_ptr,
                                    step_rt.keyframe_len,
                                    #component,
                                );
                            }
                        });
                        quote! {
                            #[inline(always)]
                            fn #step_ident(
                                step_rt: &mut ParallelProcessStepRuntime<'_>,
                            ) -> cu29::curuntime::ProcessStepResult {
                                let clock = step_rt.clock;
                                let execution_probe = step_rt.execution_probe;
                                let monitor = step_rt.monitor;
                                #keyframe_local
                                let clid = step_rt.clid;
                                let ctx = &mut step_rt.ctx;
                                // SAFETY: each generated step projects only the message fields
                                // authorized by the validated schedule. Taking a raw pointer to
                                // the tuple avoids borrowing unrelated cache-isolated regions.
                                let msgs = unsafe {
                                    core::ptr::addr_of_mut!((*step_rt.culist).msgs.0)
                                };
                                #[allow(unused_macros)]
                                macro_rules! __cu_publication { ($field:tt) => { unsafe { &(*msgs).$field.value } }; }
                                #[allow(unused_macros)]
                                macro_rules! __cu_input {
                                    #worker_reads
                                    ($field:tt) => { unsafe { &(*msgs).$field.value } };
                                    ($field:tt, $port:tt) => {
                                        unsafe { &(*msgs).$field.value.$port }
                                    };
                                }
                                #[allow(unused_macros)]
                                macro_rules! __cu_output {
                                    #future_output_arm
                                    #worker_writes
                                    ($field:tt) => { unsafe { &mut (*msgs).$field.value } };
                                    ($field:tt, $port:tt) => {
                                        unsafe { &mut (*msgs).$field.value.$port }
                                    };
                                }
                                #step_code
                            }
                        }
                    })
                    .collect();
            (parallel_process_step_idents, parallel_process_step_fn_defs)
        } else {
            (Vec::new(), Vec::new())
        };
        let parallel_process_stage_count_tokens =
            proc_macro2::Literal::usize_unsuffixed(parallel_process_step_idents.len());
        let parallel_task_ptrs_type = if runtime_task_types.is_empty() {
            quote! { () }
        } else {
            let elems = runtime_task_types
                .iter()
                .map(|ty| quote! { ParallelSharedPtr<#ty> });
            quote! { (#(#elems),*,) }
        };
        let parallel_task_ptr_values = if runtime_task_types.is_empty() {
            quote! { () }
        } else {
            let elems = (0..runtime_task_types.len()).map(|index| {
                let index = syn::Index::from(index);
                quote! { ParallelSharedPtr::new(&mut runtime.tasks.#index.value as *mut _) }
            });
            quote! { (#(#elems),*,) }
        };
        let parallel_bridge_ptrs_type = if bridge_runtime_types.is_empty() {
            quote! { () }
        } else {
            let elems = bridge_runtime_types
                .iter()
                .map(|ty| quote! { ParallelSharedPtr<#ty> });
            quote! { (#(#elems),*,) }
        };
        let parallel_bridge_ptr_values = if bridge_runtime_types.is_empty() {
            quote! { () }
        } else {
            let elems = (0..bridge_runtime_types.len()).map(|index| {
                let index = syn::Index::from(index);
                quote! { ParallelSharedPtr::new(&mut runtime.bridges.#index.value as *mut _) }
            });
            quote! { (#(#elems),*,) }
        };
        let parallel_keyframe_accessor = keyframe_logging_enabled.then(|| {
            quote! {
                struct ParallelKeyFrameAccessor {
                    ptr: *mut u8,
                    len: usize,
                    component: usize,
                }

                impl ParallelKeyFrameAccessor {
                    #[inline(always)]
                    fn new(
                        ptr: *mut u8,
                        len: usize,
                        component: usize,
                    ) -> Self {
                        Self { ptr, len, component }
                    }

                    #[inline(always)]
                    fn freeze_task(
                        &self,
                        _culistid: u64,
                        task: &impl cu29::cutask::Freezable,
                    ) -> CuResult<usize> {
                        // SAFETY: generated scheduling assigns this component's
                        // disjoint region to this stage and joins before output.
                        unsafe {
                            cu29::curuntime::KeyFrame::freeze_region(
                                self.ptr,
                                self.len,
                                self.component,
                                task,
                            )
                        }
                    }

                    #[inline(always)]
                    fn freeze_any(
                        &self,
                        culistid: u64,
                        item: &impl cu29::cutask::Freezable,
                    ) -> CuResult<usize> {
                        self.freeze_task(culistid, item)
                    }
                }
            }
        });
        let parallel_process_step_keyframe_fields = keyframe_logging_enabled.then(|| {
            quote! {
                keyframe_ptr: *mut u8,
                keyframe_len: usize,
            }
        });
        let parallel_rt_support_tokens = if parallel_rt_run_supported {
            quote! {
                type ParallelTaskPtrs = #parallel_task_ptrs_type;
                type ParallelBridgePtrs = #parallel_bridge_ptrs_type;

                struct ParallelSharedPtr<T>(*mut T);

                impl<T> Clone for ParallelSharedPtr<T> {
                    #[inline(always)]
                    fn clone(&self) -> Self {
                        *self
                    }
                }

                impl<T> Copy for ParallelSharedPtr<T> {}

                impl<T> ParallelSharedPtr<T> {
                    #[inline(always)]
                    const fn new(ptr: *mut T) -> Self {
                        Self(ptr)
                    }

                    #[inline(always)]
                    const fn from_ref(ptr: *const T) -> Self {
                        Self(ptr as *mut T)
                    }

                    #[inline(always)]
                    unsafe fn as_mut<'a>(self) -> &'a mut T {
                        unsafe { &mut *self.0 }
                    }

                    #[inline(always)]
                    unsafe fn as_ref<'a>(self) -> &'a T {
                        unsafe { &*self.0 }
                    }
                }

                unsafe impl<T: Send> Send for ParallelSharedPtr<T> {}
                unsafe impl<T: Send> Sync for ParallelSharedPtr<T> {}

                #parallel_keyframe_accessor

                struct ParallelProcessStepRuntime<'a> {
                    clock: &'a RobotClock,
                    execution_probe: &'a cu29::monitoring::RuntimeExecutionProbe,
                    monitor: &'a #monitor_type,
                    task_ptrs: &'a ParallelTaskPtrs,
                    bridge_ptrs: &'a ParallelBridgePtrs,
                    #parallel_process_step_keyframe_fields
                    culist: *mut CuList,
                    clid: u64,
                    ctx: cu29::context::CuContext,
                }

                #[inline(always)]
                fn assert_parallel_rt_send_bounds()
                where
                    CuList: Send,
                    #process_step_tasks_type: Send,
                    CuBridges: Send,
                    #monitor_type: Sync,
                {
                }

                #(#parallel_process_step_fn_defs)*
            }
        } else {
            quote! {}
        };

        let config_load_stmt = if static_config {
            use static_config::StaticExpr;
            let runtime = copper_config.runtime.expr();
            let logging = copper_config.logging.expr();
            let streaming = copper_config.log_streaming.expr();
            let reject_override = std.then(|| quote!{if config_override.is_some() {return Err("Runtime overrides are disabled by static-config".into());}});
            quote! {
                #reject_override
                let config = CuConfig {runtime: #runtime, logging: #logging, log_streaming: #streaming, ..Default::default()};
                let config_source = RuntimeLifecycleConfigSource::BundledDefault;
            }
        } else {
            build_config_load_stmt(
                std,
                application_name,
                subsystem_id.as_deref(),
                &config_features,
            )
        };
        let constant_override_warning = if std {
            let comparisons = constant_fingerprints
                .iter()
                .map(|(module, id, fingerprint)| {
                    quote! { (#module, #id) => fingerprint != #fingerprint, }
                });
            Some(quote! {
                for constant in &config.constants {
                    let changed = constant
                        .semantic_fingerprint()
                        .map_or(true, |fingerprint| match (constant.module_path(), constant.id()) {
                            #(#comparisons)*
                            _ => true,
                        });
                    if changed {
                        ::cu29::prelude::warning!(
                            "Runtime configuration tried to override compile-time constant '{}'; the value baked into this binary will be used.",
                            constant.qualified_id()
                        );
                    }
                }
            })
        } else {
            None
        };

        let copperlist_count_check = quote! {
            let configured_copperlist_count = config
                .logging
                .as_ref()
                .and_then(|logging| logging.copperlist_count)
                .unwrap_or(#copperlist_count_tokens);
            if configured_copperlist_count != #copperlist_count_tokens {
                return Err(CuError::from(format!(
                    "Configured logging.copperlist_count ({configured_copperlist_count}) does not match the runtime compiled into this binary ({})",
                    #copperlist_count_tokens
                )));
            }
        };
        let planner_kind_tokens = match copper_config.planner_kind() {
            PlannerKind::Serial => quote! { cu29::config::PlannerKind::Serial },
            PlannerKind::TaskOrder => quote! { cu29::config::PlannerKind::TaskOrder },
            PlannerKind::ExplicitSchedule => {
                quote! { cu29::config::PlannerKind::ExplicitSchedule }
            }
            PlannerKind::Pipeline => quote! { cu29::config::PlannerKind::Pipeline },
        };
        let planner_config_check = quote! {
            let configured_planner_kind = config.planner_kind();
            if configured_planner_kind != #planner_kind_tokens {
                return Err(CuError::from(format!(
                    "Configured planner kind ({configured_planner_kind:?}) does not match the runtime compiled into this binary ({:?})",
                    #planner_kind_tokens,
                )));
            }
            if configured_planner_kind == cu29::config::PlannerKind::Pipeline {
                let configured_max_in_flight = config
                    .planner_config()
                    .expect("Pipeline planner configuration disappeared")
                    .configured_window(config.logging.as_ref().and_then(|l| l.copperlist_count))?;
                if configured_max_in_flight != #pipeline_max_in_flight_tokens {
                    return Err(CuError::from(format!(
                        "Configured Pipeline max_in_flight ({configured_max_in_flight}) does not match the runtime compiled into this binary ({})",
                        #pipeline_max_in_flight_tokens,
                    )));
                }
            }
        };
        let keyframe_logging_check = quote! {
            let configured_keyframe_logging = config
                .logging
                .as_ref()
                .is_none_or(|logging| logging.enable_keyframe_logging && logging.enable_task_logging);
            // A ground-side simulation may disable local output entirely while
            // retaining the generated freeze/thaw plan for received recovery points.
            if configured_keyframe_logging != #local_keyframe_logging_enabled
                && !(#live_replay && !configured_keyframe_logging) {
                return Err(CuError::from(format!(
                    "Configured keyframe logging ({configured_keyframe_logging}) does not match the runtime compiled into this binary ({})",
                    #local_keyframe_logging_enabled
                )));
            }
        };
        let logstream_topology_check = if logstream_enabled {
            let expected_count = logstream_resource_specs.len();
            let destination_checks = logstream_resource_specs.iter().map(|spec| {
                let index = syn::Index::from(spec.destination_index);
                let destination = &copper_config
                    .log_streaming
                    .as_ref()
                    .expect("logstream specs require config")
                    .destinations[spec.destination_index];
                let expected_id = LitStr::new(&destination.id, Span::call_site());
                let expected_type = LitStr::new(&destination.transport.type_, Span::call_site());
                let expected_resource =
                    LitStr::new(&destination.transport.resource, Span::call_site());
                let expected_feedback = match &destination.feedback {
                    Some(feedback) => {
                        let ty = LitStr::new(&feedback.transport.type_, Span::call_site());
                        let resource = LitStr::new(&feedback.transport.resource, Span::call_site());
                        quote! { Some((#ty, #resource)) }
                    }
                    None => quote! { None },
                };
                quote! {
                    let destination = &configured_logstream_destinations[#index];
                    if destination.id != #expected_id
                        || destination.transport.type_ != #expected_type
                        || destination.transport.resource != #expected_resource
                        || destination.feedback.as_ref().map(|f| (f.transport.type_.as_str(), f.transport.resource.as_str())) != #expected_feedback
                    {
                        return Err(CuError::from(format!(
                            "Configured log_streaming destination topology at index {} does not match the runtime compiled into this binary",
                            #index,
                        )));
                    }
                }
            });
            quote! {
                let configured_logstream_destinations = config
                    .log_streaming
                    .as_ref()
                    .map_or(&[][..], |streaming| streaming.destinations.as_slice());
                if configured_logstream_destinations.len() != #expected_count {
                    return Err(CuError::from(format!(
                        "Configured log_streaming destination count ({}) does not match the runtime compiled into this binary ({})",
                        configured_logstream_destinations.len(),
                        #expected_count,
                    )));
                }
                #(#destination_checks)*
            }
        } else {
            quote! {}
        };

        let prepare_config_sig = if std {
            quote! {
                fn prepare_config(
                    instance_id: u32,
                    config_override: Option<CuConfig>,
                ) -> CuResult<(CuConfig, RuntimeLifecycleConfigSource)>
            }
        } else {
            quote! {
                fn prepare_config() -> CuResult<(CuConfig, RuntimeLifecycleConfigSource)>
            }
        };

        let prepare_config_call = if std {
            quote! { Self::prepare_config(instance_id, config_override)? }
        } else {
            quote! { Self::prepare_config()? }
        };

        let prepare_resources_sig = if std {
            quote! {
                pub fn prepare_resources_for_instance(
                    instance_id: u32,
                    config_override: Option<CuConfig>,
                ) -> CuResult<AppResources>
            }
        } else {
            quote! {
                pub fn prepare_resources() -> CuResult<AppResources>
            }
        };

        let prepare_resources_compat_fn = if std {
            Some(quote! {
                pub fn prepare_resources(
                    config_override: Option<CuConfig>,
                ) -> CuResult<AppResources> {
                    Self::prepare_resources_for_instance(0, config_override)
                }
            })
        } else {
            None
        };

        let init_resources_compat_fn = if std {
            Some(quote! {
                pub fn init_resources_for_instance(
                    instance_id: u32,
                    config_override: Option<CuConfig>,
                ) -> CuResult<AppResources> {
                    Self::prepare_resources_for_instance(instance_id, config_override)
                }

                pub fn init_resources(
                    config_override: Option<CuConfig>,
                ) -> CuResult<AppResources> {
                    Self::prepare_resources(config_override)
                }
            })
        } else {
            Some(quote! {
                pub fn init_resources() -> CuResult<AppResources> {
                    Self::prepare_resources()
                }
            })
        };

        let build_with_resources_logstream_param = if manual {
            quote!{manual_destination: Option<::cu29::logstream::manual::ManualDestination>,}
        } else if logstream_enabled {
            quote! {
                logstream: Option<::cu29::logstream::TelemetryDestination>,
            }
        } else {
            quote! {}
        };
        let local_sink_bound = quote! {
            ::cu29::__private::LocalCopperListSink<S, L> + ::cu29::prelude::WriteStream<#mission_mod::CuList> + 'static
        };
        let build_with_resources_sig = if sim_mode {
            quote! {
                fn build_with_resources<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static, Local: #local_sink_bound>(
                    clock: RobotClock,
                    unified_logger: Arc<Mutex<L>>,
                    app_resources: AppResources,
                    instance_id: u32,
                    #build_with_resources_logstream_param
                    sim_callback: &mut impl FnMut(SimStep) -> SimOverride,
                ) -> CuResult<Self>
            }
        } else {
            quote! {
                fn build_with_resources<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static, Local: #local_sink_bound>(
                    clock: RobotClock,
                    unified_logger: Arc<Mutex<L>>,
                    app_resources: AppResources,
                    instance_id: u32,
                    #build_with_resources_logstream_param
                ) -> CuResult<Self>
            }
        };
        let parallel_rt_metadata_arg = if std {
            Some(quote! {
                &#mission_mod::PARALLEL_RT_METADATA,
            })
        } else {
            None
        };

        let shutdown_setup = (std && signal_handler).then(|| quote! {
            cu29::install_shutdown_handler()?;
        });
        let shutdown_requested = if std && signal_handler {
            quote!(cu29::shutdown_requested())
        } else {
            quote!(false)
        };

        let iteration = if std {
            quote! { match std::panic::catch_unwind(std::panic::AssertUnwindSafe(
                        || <Self as #app_trait<S, L>>::run_one_iteration(self, #sim_callback_arg)
                    )) {
                        Ok(result) => result,
                        Err(payload) => {
                            self.stop_reason = cu29::curuntime::RuntimeStopReason::Panic;
                            let panic_message = cu29::monitoring::panic_payload_to_string(payload.as_ref());
                            self.copper_runtime.monitor.process_panic(&panic_message);
                            let _ = self.log_runtime_lifecycle_event(RuntimeLifecycleEvent::Panic {
                                message: panic_message.clone(),
                                file: None,
                                line: None,
                                column: None,
                            });
                            Err(CuError::from(format!(
                                "Panic while running one iteration: {}",
                                panic_message
                            )))
                        }
                    } }
        } else {
            quote! { <Self as #app_trait<S, L>>::run_one_iteration(self, #sim_callback_arg) }
        };
        let service_between_iterations = manual.then(|| quote! {
            let result = result.and_then(|()| {
                if let Some(sender) = &mut self.manual_telemetry {
                    sender.service(&mut self.copper_runtime.copperlists_manager)?;
                }
                Ok(())
            });
        });
        let run_loop = quote! {{
            let mut rate_limiter = self.copper_runtime.runtime_config.rate_target_hz
                .map(|rate| cu29::curuntime::LoopRateLimiter::from_rate_target_hz(
                    rate, self.copper_runtime.clock_ref(),
                )).transpose()?;
            loop {
                if #shutdown_requested { break Ok(cu29::app::CuRunExit::Shutdown); }
                if should_stop() { break Ok(cu29::app::CuRunExit::Requested); }
                if let Err(error) = #iteration {
                    if self.stop_reason != cu29::curuntime::RuntimeStopReason::Panic {
                        self.stop_reason = cu29::curuntime::RuntimeStopReason::Error;
                    }
                    break Err(error);
                }
                if let Some(limiter) = rate_limiter.as_mut() {
                    let tick = limiter.wait_for_tick(self.copper_runtime.clock_ref());
                    let culistid = self.copper_runtime.copperlists_manager.next_cl_id();
                    self.copper_runtime.monitor.observe_loop_tick(culistid, tick);
                }
            }
        }};

        let parallel_keyframe_runtime = keyframe_logging_enabled.then(|| {
            quote! {
                let keyframe_interval = runtime.keyframes_manager.capture_interval();
            }
        });
        let parallel_keyframe_reset = keyframe_logging_enabled.then(|| {
            quote! {
                if let Some(keyframe) = culist.keyframe_mut() {
                    keyframe.reset_distributed(clid, clock.now(), keyframe_interval);
                }
            }
        });
        let parallel_keyframe_capture = if keyframe_logging_enabled {
            quote! { let (keyframe_ptr, keyframe_len) = culist.keyframe_capture(); }
        } else {
            quote! {
                let keyframe_ptr = core::ptr::null_mut();
                let keyframe_len = 0usize;
            }
        };
        let parallel_keyframe_finish = if keyframe_logging_enabled {
            quote! { (cl_manager.last_keyframe_bytes, cl_manager.dropped_keyframes_total()) }
        } else {
            quote! { (0u64, 0u64) }
        };

        #[cfg(feature = "macro_debug")]
        eprintln!("[build the run methods]");
        let lane_executor_tokens = if parallel_rt_run_supported {
            match build_lane_executor_tokens(
                lane_plan.expect("distributed plan"),
                &culist_plan,
                &parallel_process_step_idents,
                &mission_mod,
                keyframe_logging_enabled,
            ) {
                Ok(tokens) => Some(tokens),
                Err(error) => {
                    return return_error(format!("Mission '{mission}': {error}"));
                }
            }
        } else {
            None
        };
        let make_run_body = |managed: bool| if let Some(lane) = &lane_executor_tokens {
            let LaneExecutorTokens {
                worker_spawns: lane_worker_spawns,
                dispatcher_scheduling: lane_dispatcher_scheduling,
                completion_ready: lane_completion_ready,
                copperlists_per_cycle: lane_copperlists_per_cycle,
                max_in_flight: lane_max_in_flight,
                workers: lane_workers,
            } = lane;
            let start = (!managed).then(|| quote! {
                <Self as #app_trait<S, L>>::start_all_tasks(self)?;
                tasks_started = true;
            });
            let owner_state = (!managed).then(|| quote! {
                let mut tasks_started = false;
                let should_stop = || false;
            });
            let finish = if managed {
                quote! { result.map(|()| exit) }
            } else {
                quote! {
                    let _ = exit;
                    let stop_result = if tasks_started {
                        <Self as #app_trait<S, L>>::stop_all_tasks(self, #sim_callback_arg)
                    } else { Ok(()) };
                    let shutdown_result = if stop_result.is_ok() { self.log_shutdown_completed() } else { Ok(()) };
                    cu29::curuntime::combine_output_results(result, cu29::curuntime::combine_output_results(stop_result, shutdown_result))
                }
            };
            quote! {
                #shutdown_setup
                #owner_state
                let mut exit = cu29::app::CuRunExit::Requested;
                let result = std::thread::scope(|scope| -> CuResult<()> {
                    #mission_mod::assert_parallel_rt_send_bounds();
                    let _log_scope = self.logger_runtime.enter();
                    #lane_dispatcher_scheduling
                    #start

                    let runtime = &mut self.copper_runtime;
                    let clock_handle = runtime.clock();
                    let clock = &clock_handle;
                    let instance_id = runtime.instance_id();
                    let subsystem_code = runtime.subsystem_code();
                    let execution_probe_ptr =
                        #mission_mod::ParallelSharedPtr::from_ref(
                            runtime.execution_probe.as_ref() as *const _,
                        );
                    let monitor_ptr =
                        #mission_mod::ParallelSharedPtr::from_ref(
                            &runtime.monitor as *const _,
                        );
                    let task_ptrs: #mission_mod::ParallelTaskPtrs = #parallel_task_ptr_values;
                    let bridge_ptrs: #mission_mod::ParallelBridgePtrs = #parallel_bridge_ptr_values;
                    let mut reservations = runtime.copperlists_manager.take_dispatch_slots();
                    #parallel_keyframe_runtime
                    let start_clid = runtime.copperlists_manager.next_cl_id();
                    runtime.parallel_rt.reset_cursors(start_clid);
                    debug_assert_eq!(
                        runtime.parallel_rt.metadata().process_stage_count(),
                        #parallel_process_stage_count_tokens,
                    );
                    let max_in_flight = #lane_max_in_flight;
                    debug_assert_eq!(runtime.parallel_rt.in_flight_limit(), max_in_flight);
                    let copperlists_per_cycle = #lane_copperlists_per_cycle;
                    let lanes = std::sync::Arc::new(cu29::parallel_rt::LaneExecutor::new(
                        start_clid,
                        max_in_flight,
                        #lane_copperlists_per_cycle as u32,
                        #lane_workers,
                    ));
                    let mut in_flight_slots: Vec<Option<cu29::arena::CuSlotLease<CuStampedDataSet>>> =
                        (0..max_in_flight).map(|_| None).collect();
                    let mut lane_handles = Vec::with_capacity(#lane_workers);
                    // Keep all live leases until the lanes have joined, including
                    // when a dispatcher callback or a thread spawn unwinds.
                    let execution_result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| -> CuResult<()> {
                        let logger_runtime = &self.logger_runtime;
                        #(#lane_worker_spawns)*
                        let runtime = &mut self.copper_runtime;
                        let monitor = &runtime.monitor;
                        let cl_manager = &mut runtime.copperlists_manager;
                        let parallel_rt = &runtime.parallel_rt;

                        let mut dispatch_limiter = runtime
                        .runtime_config
                        .rate_target_hz
                        .map(|rate| cu29::curuntime::LoopRateLimiter::from_rate_target_hz(rate, clock))
                        .transpose()?;
                    let mut output_slot_wait = cu29::curuntime::OutputSlotWait::default();
                    let mut output_slot_waits = vec![cu29::clock::CuDuration::MIN; max_in_flight];
                    let mut in_flight = 0usize;
                    // The rate deadline passed while it was all the next launch waited for.
                    let mut waited_for_deadline = false;
                    let mut stop_launching = false;
                    let mut next_launch_clid = start_clid;
                    let mut next_commit_clid = start_clid;
                    let mut fatal_error: Option<CuError> = None;
                    let mut failed_clid: Option<u64> = None;

                    loop {
                        let observed_progress = lanes.progress_generation();
                        while let Some(recycled) = cl_manager.try_reclaim_slot()? {
                            reservations.recycle(recycled);
                        }
                        if let Some((clid, error)) = lanes.take_failure() {
                            fatal_error = Some(error);
                            failed_clid = Some(clid);
                            stop_launching = true;
                        }

                        while in_flight > 0
                            && failed_clid.is_none_or(|clid| next_commit_clid < clid)
                            && #lane_completion_ready
                        {
                            if parallel_rt.current_commit_clid() != next_commit_clid {
                                fatal_error = Some(CuError::from(
                                    "Parallel commit checkpoint out of sync",
                                ));
                                stop_launching = true;
                                break;
                            }
                            let slot = (next_commit_clid % max_in_flight as u64) as usize;
                            let culist = in_flight_slots[slot]
                                .as_mut()
                                .expect("completed CopperList slot");
                            let clid = next_commit_clid;
                            debug_assert_eq!(culist.id, clid);
                            let outcome = lanes.completion_outcome(clid)?;
                            let mut commit_ctx = cu29::context::CuContext::from_runtime_metadata(
                                clock.clone(), clid, instance_id, subsystem_code,
                                #mission_mod::TASK_IDS,
                            ).with_logger(&self.logger_runtime);
                            commit_ctx.clear_current_component();
                            commit_ctx.clear_current_task();
                            let monitor_result = monitor.process_copperlist(
                                &commit_ctx,
                                #mission_mod::MONITOR_LAYOUT.view(
                                    &#mission_mod::collect_metadata(culist),
                                ),
                            );
                            if outcome == cu29::curuntime::ProcessStepOutcome::AbortCopperList {
                                if let Some(keyframe) = culist.keyframe_mut() {
                                    keyframe.discard_distributed();
                                }
                            } else {
                                #(#preprocess_logging_calls)*
                            }
                            let culist = in_flight_slots[slot].take().expect("completed CopperList slot");
                            if let cu29::curuntime::OwnedCopperListSubmission::Recycled(culist) =
                                cl_manager.submit_slot(culist)?
                            {
                                reservations.recycle(culist);
                            }
                            monitor_result?;
                            if outcome == cu29::curuntime::ProcessStepOutcome::Continue {
                                let (keyframe_bytes, dropped_keyframes_total) = #parallel_keyframe_finish;
                                monitor.observe_copperlist_io(cu29::monitoring::CopperListIoStats {
                                    raw_culist_bytes: core::mem::size_of::<CuList>() as u64
                                        + cl_manager.last_handle_bytes,
                                    handle_bytes: cl_manager.last_handle_bytes,
                                    encoded_culist_bytes: cl_manager.last_encoded_bytes,
                                    keyframe_bytes,
                                    structured_log_bytes_total: self.logger_runtime.bytes_total(),
                                    culistid: clid,
                                    dropped_copperlists_total: cl_manager.dropped_copperlists_total(),
                                    dropped_keyframes_total,
                                    output_slot_wait: output_slot_waits[slot],
                                });
                            }
                            parallel_rt.release_commit(clid + 1);
                            next_commit_clid += 1;
                            in_flight -= 1;
                        }

                        if fatal_error.is_some()
                            && failed_clid.is_none_or(|clid| next_commit_clid >= clid)
                        {
                            break;
                        }

                        if !stop_launching
                            && (next_launch_clid - start_clid).is_multiple_of(copperlists_per_cycle)
                            && (#shutdown_requested || should_stop())
                        {
                            if #shutdown_requested { exit = cu29::app::CuRunExit::Shutdown; }
                            stop_launching = true;
                            lanes.stop_admitting();
                        }
                        let mut waiting_for_storage = false;
                        // One clock read decides both the launch and the wait timeout. `None`
                        // allows a launch now, so if none happens, a worker will end the wait.
                        // A second read could return `None` with nothing in flight.
                        let until_deadline = dispatch_limiter
                            .as_ref()
                            .and_then(|limiter| limiter.remaining(clock));
                        if !stop_launching && in_flight < max_in_flight && until_deadline.is_none() {
                            let clid = next_launch_clid;
                            if let Some(mut culist) = reservations.try_admit()? {
                                #parallel_keyframe_reset
                                culist.start_processing();
                                let culist_ptr = culist.as_ptr().cast::<u8>();
                                #parallel_keyframe_capture
                                let index = (clid % max_in_flight as u64) as usize;
                                output_slot_waits[index] =
                                    output_slot_wait.take_for_launch(dispatch_limiter.as_ref());
                                in_flight_slots[index] = Some(culist);
                                lanes.admit_with_keyframe(clid, culist_ptr, keyframe_ptr, keyframe_len);
                                cl_manager.note_admission(clid + 1);
                                next_launch_clid += 1;
                                in_flight += 1;
                                if let Some(limiter) = dispatch_limiter.as_mut() {
                                    let tick = limiter.record_tick(clock, !waited_for_deadline);
                                    waited_for_deadline = false;
                                    monitor.observe_loop_tick(clid, tick);
                                }
                                continue;
                            }
                            waiting_for_storage = true;
                            waited_for_deadline = false;
                        }

                        if in_flight == 0 {
                            if stop_launching || fatal_error.is_some() {
                                break;
                            }
                        }
                        if waiting_for_storage && cl_manager.has_pending_slots() {
                            output_slot_wait.slot_wait_started(clock);
                            reservations.recycle(cl_manager.wait_reclaim_slot()?);
                            output_slot_wait.slot_returned(clock);
                            continue;
                        }
                        // From here the launch waits on execution, for capacity or for
                        // storage only in-flight CopperLists hold, so output is not what
                        // holds it back.
                        if in_flight >= max_in_flight || waiting_for_storage {
                            output_slot_wait.discard();
                        }
                        let timeout = if stop_launching {
                            None
                        } else {
                            until_deadline.map(std::time::Duration::from)
                        };
                        lanes.wait_for_progress(observed_progress, timeout);
                        // Checked after the wait: a CopperList that completes before the
                        // deadline ends the wait early, and committing it can still overrun.
                        waited_for_deadline = timeout.is_some()
                            && in_flight < max_in_flight
                            && dispatch_limiter
                                .as_ref()
                                .is_some_and(|limiter| limiter.is_ready(clock));
                    }

                        fatal_error.map_or(Ok(()), Err)
                    })).unwrap_or_else(|panic| Err(CuError::from(
                        cu29::monitoring::panic_payload_to_string(panic.as_ref())
                    )));

                    lanes.request_shutdown();
                    for handle in lane_handles.drain(..) {
                        let _ = handle.join();
                    }
                    for slot in in_flight_slots.into_iter().flatten() {
                        reservations.recycle(slot);
                    }
                    let cl_manager = &mut self.copper_runtime.copperlists_manager;
                    let cleanup_result = cl_manager.finish_dispatch(reservations);
                    if execution_result.is_err() || cleanup_result.is_err() { cl_manager.discard_reservations(); }
                    cu29::curuntime::combine_output_results(execution_result, cleanup_result)
                });

                if result.is_err() {
                    error!("A task errored out: {}", &result);
                }
                #finish
            }
        } else if managed {
            quote! { #shutdown_setup #run_loop }
        } else {
            quote! {
                #shutdown_setup
                let should_stop = || false;
                <Self as #app_trait<S, L>>::start_all_tasks(self, #sim_callback_arg)?;
                let result = (|| #run_loop)().map(|_| ());

                if result.is_err() {
                    error!("A task errored out: {}", &result);
                }
                let stop_result = <Self as #app_trait<S, L>>::stop_all_tasks(self, #sim_callback_arg);
                let shutdown_result = if stop_result.is_ok() { self.log_shutdown_completed() } else { Ok(()) };
                cu29::curuntime::combine_output_results(result, cu29::curuntime::combine_output_results(stop_result, shutdown_result))
            }
        };
        let run_body = make_run_body(false);
        let managed_impl = (!sim_mode).then(|| {
            let body = make_run_body(true);
            quote! {
                impl cu29::clock::ClockProvider for #application_name {
                    fn get_clock(&self) -> cu29::clock::RobotClock {
                        self.clock()
                    }
                }

                #[allow(deprecated)]
                impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>
                    cu29::app::CuManagedApplication<S, L> for #application_name {
                    fn run_managed(&mut self, mut should_stop: impl FnMut() -> bool) -> CuResult<cu29::app::CuRunExit> {
                        #body
                    }
                }
            }
        });
        let capture_manager = if fixed_keyframes {
            quote!(self.keyframe_capture)
        } else {
            quote!(self.copper_runtime.keyframes_manager)
        };
        let keyframe_close = quote!(#capture_manager.close_output());
        let keyframe_manager_binding = keyframe_logging_enabled.then(|| {
            if fixed_keyframes { quote!(let kf_manager = &mut self.keyframe_capture;) }
            else { quote!(let kf_manager = &mut runtime.keyframes_manager;) }
        });
        let keyframe_reset = keyframe_logging_enabled.then(|| {
            if fixed_keyframes { quote!(kf_manager.reset(clid, clock);) }
            else { quote!(kf_manager.try_reset(clid, clock)?;) }
        });
        let keyframe_poll = (keyframe_logging_enabled && !fixed_keyframes)
            .then(|| quote!(cl_manager.poll_keyframes(kf_manager)?;));
        let completed_output = if fixed_keyframes {
            quote! {
                let fixed_keyframe_bytes = kf_manager.finish();
                cl_manager.end_of_processing(clid)?;
            }
        } else if keyframe_logging_enabled {
            quote!(cl_manager.end_of_processing_with_keyframes(clid, kf_manager)?;)
        } else {
            quote!(cl_manager.end_of_processing(clid)?;)
        };
        let (keyframe_bytes, dropped_keyframes_total) = if fixed_keyframes {
            (quote!(fixed_keyframe_bytes), quote!(kf_manager.dropped))
        } else if keyframe_logging_enabled {
            (quote!(cl_manager.last_keyframe_bytes), quote!(cl_manager.dropped_keyframes_total()))
        } else {
            (quote!(0), quote!(0))
        };
        let prepare_arena_keyframes = parallel_rt_run_supported.then(|| {
            quote! {
                runtime
                    .copperlists_manager
                    .prepare_keyframes(&kf_manager.capture_capacities);
            }
        });
        let prepare_manual_frames = manual.then(||quote!{runtime.copperlists_manager.prepare_manual_keyframes(kf_manager)?;});
        let keyframe_preallocation = if fixed_keyframes {
            Some(quote! {
                let tasks = &self.copper_runtime.tasks;
                let __cu_bridges = &self.copper_runtime.bridges;
                self.keyframe_capture.check_initial_capacity(|kf_manager| {
                    #(#keyframe_preallocation_code)*
                    Ok(())
                });
            })
        } else { keyframe_logging_enabled.then(|| {
            quote! {
                {
                    let runtime = &mut self.copper_runtime;
                    let tasks = &runtime.tasks;
                    let __cu_bridges = &runtime.bridges;
                    let kf_manager = &mut runtime.keyframes_manager;
                    runtime.copperlists_manager.reclaim_keyframes(kf_manager)?;
                    kf_manager.begin_capture_preallocation();
                    #(#keyframe_preallocation_code)*
                    kf_manager.finish_capture_preallocation()?;
                    #prepare_manual_frames
                    #prepare_arena_keyframes
                }
            }
        }) };


        let live_completed = live_replay.then(|| {
            quote! {
                let _ = sim_callback(SimStep::CopperListCompleted(culist));
            }
        });
        let live_replay_impl = if live_replay {
            live_twin::runtime_support(
                &culist_schedule.direct_deliveries,
                application_name,
                &mission_mod,
                mission_index,
                &culist_plan,
                &culist_exec_entities,
            )
        } else {
            quote! {}
        };
        let pipeline_iteration_keyframe = keyframe_logging_enabled.then(|| {
            quote! {
                if let Some(keyframe) = culist.keyframe_mut() {
                    keyframe.reset_distributed(
                        clid,
                        clock.now(),
                        runtime.keyframes_manager.capture_interval(),
                    );
                }
                let (keyframe_ptr, keyframe_len) = culist.keyframe_capture();
            }
        });
        let pipeline_iteration_keyframe_field =
            keyframe_logging_enabled.then(|| quote! { keyframe_ptr, keyframe_len, });
        let (serial_admission, serial_future_output_arm) = if culist_schedule.reservation_horizon > 0 {
            (quote! { let (culist, mut future_lists) = cl_manager.create_with_window()?; }, quote! {
                (future $offset:expr, $field:tt $(.$port:tt)?, $use_field:expr) => {
                    future_lists.with_field($offset, |msgs| &mut msgs.0.$field $(.$port)?, $use_field)
                };
            })
        } else {
            (quote! { let culist = cl_manager.create()?; }, quote! {})
        };
        let restore_arrivals = (sim_mode && culist_schedule.reservation_horizon > 0).then(|| quote! {
            if let SimOverride::Errored(reason) = sim_callback(SimStep::DelayedInputs(&mut culist.msgs)) {
                return Err(reason.into());
            }
        });
        let discard_unfinished_deliveries = culist_plan.steps.iter().filter_map(|unit| {
            let CuExecutionUnit::Step(step) = unit else { return None };
            if step.phase != CuStepPhase::AnytimeBase { return None; }
            let index = step.output_msg_pack.as_ref()?.culist_index;
            let offset = *culist_schedule.direct_deliveries.get(&index)? as usize;
            let field = int2sliceindex(index);
            let job = anytime_job_ident(&step.node.get_id());
            Some(quote! {
                if __cu_abort_copperlist && #job.is_some() {
                    __cu_output!(future #offset, #field, |message| {
                        message.clear_payload();
                        message.tov = Tov::None;
                    }).ok_or_else(|| CuError::from("Missing destination for interrupted anytime task"))?;
                }
            })
        });
        let iteration_body = if parallel_rt_run_supported {
            quote! {
                // Explicit stepping uses one lease from the same arena and the
                // same generated component stages as the Pipeline run loop.
                let runtime = &mut self.copper_runtime;
                let clock = runtime.clock();
                let instance_id = runtime.instance_id();
                let subsystem_code = runtime.subsystem_code();
                let task_ptrs: #mission_mod::ParallelTaskPtrs = #parallel_task_ptr_values;
                let bridge_ptrs: #mission_mod::ParallelBridgePtrs = #parallel_bridge_ptr_values;
                let monitor = &runtime.monitor;
                let cl_manager = &mut runtime.copperlists_manager;
                let clid = cl_manager.next_cl_id();
                let mut culist = cl_manager.admit_iteration_slot()?;
                let processed = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| -> CuResult<_> {
                    use cu29::curuntime::ProcessStepOutcome;
                    culist.start_processing();
                    #pipeline_iteration_keyframe
                    let mut step_rt = #mission_mod::ParallelProcessStepRuntime {
                        clock: &clock,
                        execution_probe: runtime.execution_probe.as_ref(),
                        monitor,
                        task_ptrs: &task_ptrs,
                        bridge_ptrs: &bridge_ptrs,
                        #pipeline_iteration_keyframe_field
                        culist: culist.as_ptr(),
                        clid,
                        ctx: cu29::context::CuContext::from_runtime_metadata(
                            clock.clone(), clid, instance_id, subsystem_code,
                            #mission_mod::TASK_IDS,
                        ).with_logger(&self.logger_runtime),
                    };
                    let outcome = 'steps: {
                        #(
                            if #parallel_process_step_idents(&mut step_rt)? == ProcessStepOutcome::AbortCopperList {
                                break 'steps ProcessStepOutcome::AbortCopperList;
                            }
                        )*
                        ProcessStepOutcome::Continue
                    };
                    if outcome == ProcessStepOutcome::AbortCopperList {
                        if let Some(keyframe) = culist.keyframe_mut() { keyframe.discard_distributed(); }
                    }
                    step_rt.ctx.clear_current_component();
                    step_rt.ctx.clear_current_task();
                    let monitor_result = monitor.process_copperlist(
                        &step_rt.ctx,
                        #mission_mod::MONITOR_LAYOUT.view(&#mission_mod::collect_metadata(&culist)),
                    );
                    if outcome == ProcessStepOutcome::Continue { #(#preprocess_logging_calls)* }
                    Ok((outcome, monitor_result))
                }));
                let (outcome, monitor_result) = match processed {
                    Ok(Ok(result)) => result,
                    Ok(Err(error)) => {
                        cl_manager.recycle_slot(culist);
                        return Err(error);
                    }
                    Err(panic) => {
                        cl_manager.recycle_slot(culist);
                        cl_manager.discard_reservations();
                        std::panic::resume_unwind(panic);
                    }
                };
                if let cu29::curuntime::OwnedCopperListSubmission::Recycled(slot) =
                    cl_manager.submit_slot(culist)?
                {
                    cl_manager.recycle_slot(slot);
                }
                monitor_result?;
                if outcome == cu29::curuntime::ProcessStepOutcome::AbortCopperList { return Ok(()); }
                monitor.observe_copperlist_io(cu29::monitoring::CopperListIoStats {
                    raw_culist_bytes: core::mem::size_of::<CuList>() as u64
                        + cl_manager.last_handle_bytes,
                    handle_bytes: cl_manager.last_handle_bytes,
                    encoded_culist_bytes: cl_manager.last_encoded_bytes,
                    keyframe_bytes: cl_manager.last_keyframe_bytes,
                    structured_log_bytes_total: self.logger_runtime.bytes_total(),
                    culistid: clid,
                    dropped_copperlists_total: cl_manager.dropped_copperlists_total(),
                    dropped_keyframes_total: cl_manager.dropped_keyframes_total(),
                    output_slot_wait: cu29::clock::CuDuration::MIN,
                });
                Ok(())
            }
        } else {
            quote! {
                // Pre-explode the runtime to avoid complexity with partial borrowing in the generated code.
                let runtime = &mut self.copper_runtime;
                let clock_handle = runtime.clock();
                let clock = &clock_handle;
                let instance_id = runtime.instance_id();
                let subsystem_code = runtime.subsystem_code();
                let execution_probe = &runtime.execution_probe;
                let monitor = &mut runtime.monitor;
                let tasks = &mut runtime.tasks;
                let __cu_bridges = &mut runtime.bridges;
                let cl_manager = &mut runtime.copperlists_manager;
                #keyframe_manager_binding
                let iteration_clid = cl_manager.next_cl_id();
                let mut ctx = cu29::context::CuContext::from_runtime_metadata(
                    clock.clone(), iteration_clid, instance_id, subsystem_code,
                    #mission_mod::TASK_IDS,
                ).with_logger(&self.logger_runtime);
                let mut __cu_abort_copperlist = false;
                #(#preprocess_calls)*
                #keyframe_poll
                #serial_admission
                #restore_arrivals
                let clid = culist.id;
                debug_assert_eq!(clid, iteration_clid);
                #keyframe_reset
                culist.change_state(cu29::copperlist::CopperListState::Processing);
                let mut ctx = cu29::context::CuContext::from_runtime_metadata(
                    clock.clone(), iteration_clid, instance_id, subsystem_code,
                    #mission_mod::TASK_IDS,
                ).with_logger(&self.logger_runtime);
                {
                    let msgs = &mut culist.msgs.0;
                    #[allow(unused_macros)]
                    macro_rules! __cu_publication { ($field:tt) => { &msgs.$field }; }
                    #[allow(unused_macros)]
                    macro_rules! __cu_input {
                        #serial_reads
                        ($field:tt) => { &msgs.$field };
                        ($field:tt, $port:tt) => { &msgs.$field.$port };
                    }
                    #[allow(unused_macros)]
                    macro_rules! __cu_output {
                        #serial_future_output_arm
                        #serial_writes
                        ($field:tt) => { &mut msgs.$field };
                        ($field:tt, $port:tt) => { &mut msgs.$field.$port };
                    }
                    #(#anytime_job_locals)*
                    '__cu_process_steps: {
                        #(#runtime_plan_code)*
                    }
                    // An unrelated step can abort between the base and last refine.
                    #(#discard_unfinished_deliveries)*
                }
                if __cu_abort_copperlist {
                    ctx.clear_current_component();
                    ctx.clear_current_task();
                    let monitor_result = monitor.process_copperlist(
                        &ctx,
                        #mission_mod::MONITOR_LAYOUT.view(&#mission_mod::collect_metadata(&culist)),
                    );
                    cl_manager.end_of_processing(clid)?;
                    monitor_result?;
                    return Ok(());
                }
                ctx.clear_current_component();
                ctx.clear_current_task();
                let monitor_result = monitor.process_copperlist(
                    &ctx,
                    #mission_mod::MONITOR_LAYOUT.view(&#mission_mod::collect_metadata(&culist)),
                );
                #(#preprocess_logging_calls)*
                #live_completed
                monitor_result?;
                #(#postprocess_calls)*
                #completed_output
                monitor.observe_copperlist_io(cu29::monitoring::CopperListIoStats {
                    raw_culist_bytes: core::mem::size_of::<CuList>() as u64
                        + cl_manager.last_handle_bytes,
                    handle_bytes: cl_manager.last_handle_bytes,
                    encoded_culist_bytes: cl_manager.last_encoded_bytes,
                    keyframe_bytes: #keyframe_bytes,
                    structured_log_bytes_total: self.logger_runtime.bytes_total(),
                    culistid: clid,
                    dropped_copperlists_total: cl_manager.dropped_copperlists_total(),
                    dropped_keyframes_total: #dropped_keyframes_total,
                    output_slot_wait: cu29::clock::CuDuration::MIN,
                });
                Ok(())
            }
        };
        let mission_event = |event:proc_macro2::TokenStream| {
            if sim_mode && !transitions.is_empty() {
                quote! {
                    let record = self.record_lifecycle_event(#event)?;
                    let _ = sim_callback(SimStep::MissionLifecycle { mission:#mission, record });
                }
            } else {
                quote! { self.log_runtime_lifecycle_event(#event)?; }
            }
        };
        let started = mission_event(quote!(RuntimeLifecycleEvent::MissionStarted));
        let stopped = mission_event(quote!(RuntimeLifecycleEvent::MissionStopped {reason:self.stop_reason}));
        let stop_components_sig = if sim_mode {
            quote! { pub(super) fn stop_components(&mut self, sim_callback: &mut impl FnMut(SimStep) -> SimOverride) -> CuResult<()> }
        } else { quote! { pub(super) fn stop_components(&mut self) -> CuResult<()> } };
        let take_live = (live_count!=0).then(||quote!{let __cu_live = ::core::mem::replace(&mut self.__cu_live,[false;#live_count]);});
        let stop_components = quote! {
            #stop_components_sig {
                let _log_scope = self.logger_runtime.enter();
                // A panicking iteration can leave an unpublished CopperList active.
                // Recycle it before draining completed output during shutdown.
                self.copper_runtime.copperlists_manager.discard_current();
                self.copper_runtime.copperlists_manager.discard_reservations();
                let result: CuResult<()> = (|| {
                let lifecycle_clid = self.copper_runtime.copperlists_manager.last_cl_id();
                let mut ctx = cu29::context::CuContext::from_runtime_metadata(
                    self.copper_runtime.clock(),
                    lifecycle_clid,
                    self.copper_runtime.instance_id(),
                    self.copper_runtime.subsystem_code(),
                    #mission_mod::TASK_IDS,
                ).with_logger(&self.logger_runtime);
                #(#stop_calls)*
                ctx.clear_current_component();
                ctx.clear_current_task();
                self.copper_runtime.monitor.stop(&ctx)?;
                Ok(())
                })();
                let drain_result = self.copper_runtime.copperlists_manager.finish_pending();
                let result = cu29::curuntime::combine_output_results(result, drain_result);
                let clock_result: CuResult<()> = (|| { #clock_stop Ok(()) })();
                let result = cu29::curuntime::combine_output_results(result, clock_result);
                let result = if result.is_err() {
                    let cl_close = self.copper_runtime.copperlists_manager.close_output();
                    let kf_close = #keyframe_close;
                    let logs_flush = self.logger_runtime.try_flush();
                    cu29::curuntime::combine_output_results(result, cu29::curuntime::combine_output_results(cl_close, cu29::curuntime::combine_output_results(kf_close, logs_flush)))
                } else { result };
                match result {
                    Ok(()) => {
                        #stopped
                        self.lifecycle_running = false;
                        self.stop_reason = cu29::curuntime::RuntimeStopReason::Requested;
                        Ok(())
                    }
                    Err(error) => {
                        let _ = self.log_runtime_lifecycle_event(RuntimeLifecycleEvent::LifecycleFailed {
                            operation: cu29::curuntime::RuntimeLifecycleOperation::Stop, error: error.to_string(),
                        });
                        Err(error)
                    }
                }
            }
        };
        let drop_stop = if sim_mode {
            quote! { self.stop_components(&mut |_| SimOverride::ExecuteByRuntime) }
        } else { quote! { self.stop_components() } };
        let drop_panic = std.then(|| quote! {
            if std::thread::panicking() {
                self.stop_reason = cu29::curuntime::RuntimeStopReason::Panic;
                let _ = self.log_runtime_lifecycle_event(RuntimeLifecycleEvent::Panic {
                    message: "Application is unwinding after a panic".to_string(), file: None, line: None, column: None,
                });
            }
        });
        let app_drop_impl = quote! {
            impl Drop for #application_name {
                fn drop(&mut self) {
                    if self.shutdown_completed { return; }
                    #migration_lifecycle
                    #drop_panic
                    if self.lifecycle_running && #drop_stop.is_err() { return; }
                    if let Err(error) = self.log_shutdown_completed() {
                        let _ = self.log_runtime_lifecycle_event(RuntimeLifecycleEvent::LifecycleFailed {
                            operation: cu29::curuntime::RuntimeLifecycleOperation::Shutdown, error: error.to_string(),
                        });
                    }
                }
            }
        };
        let run_methods: proc_macro2::TokenStream = quote! {

            #optimize_iteration
            #run_one_iteration {
                let _log_scope = self.logger_runtime.enter();
                let result: CuResult<()> = (|| { #clock_maintain #iteration_body })();
                #service_between_iterations
                if let Err(error) = &result {
                    self.copper_runtime.copperlists_manager.discard_current();
                    self.copper_runtime.copperlists_manager.discard_reservations();
                    let _ = self.log_runtime_lifecycle_event(RuntimeLifecycleEvent::LifecycleFailed {
                        operation: cu29::curuntime::RuntimeLifecycleOperation::Iteration, error: error.to_string(),
                    });
                }
                result
            }

            fn restore_keyframe(&mut self, keyframe: &KeyFrame) -> CuResult<()> {
                let _log_scope = self.logger_runtime.enter();
                let runtime = &mut self.copper_runtime;
                let clock_handle = runtime.clock();
                let clock = &clock_handle;
                let tasks = &mut runtime.tasks;
                let __cu_bridges = &mut runtime.bridges;
                runtime.copperlists_manager.discard_reservations();
                let mut frames = cu29::curuntime::KeyFramePayloadReader::new(keyframe)?;
                #(#keyframe_restore_code)*
                frames.finish()?;
                Ok(())
            }

            #optimize_setup
            #start_all_tasks {
                let _log_scope = self.logger_runtime.enter();
                self.lifecycle_running = true;
                #take_live
                let result: CuResult<()> = (|| {
                #clock_start
                let lifecycle_clid = self.copper_runtime.copperlists_manager.last_cl_id();
                let mut ctx = cu29::context::CuContext::from_runtime_metadata(
                    self.copper_runtime.clock(),
                    lifecycle_clid,
                    self.copper_runtime.instance_id(),
                    self.copper_runtime.subsystem_code(),
                    #mission_mod::TASK_IDS,
                ).with_logger(&self.logger_runtime);
                #(#start_calls)*
                #keyframe_preallocation
                ctx.clear_current_component();
                ctx.clear_current_task();
                self.copper_runtime.monitor.start(&ctx)?;
                Ok(())
                })();
                match result {
                    Ok(()) => {
                        #started
                        self.lifecycle_running = true;
                        Ok(())
                    }
                    Err(error) => {
                        let _ = self.log_runtime_lifecycle_event(RuntimeLifecycleEvent::LifecycleFailed {
                            operation: cu29::curuntime::RuntimeLifecycleOperation::Start, error: error.to_string(),
                        });
                        Err(error)
                    }
                }
            }

            #optimize_setup
            #stop_all_tasks { self.stop_components(#sim_callback_arg) }

            #run {
                #run_body
            }
        };

        let tasks_type = if sim_mode {
            quote!(CuSimTasks)
        } else {
            quote!(CuTasks)
        };

        let tasks_instanciator_fn = if sim_mode {
            quote!(tasks_instanciator_sim)
        } else {
            quote!(tasks_instanciator)
        };

        let app_impl_decl = if sim_mode {
            quote!(impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static> CuSimApplication<S, L> for #application_name)
        } else {
            quote!(impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static> CuApplication<S, L> for #application_name)
        };

        let simstep_type_decl = if sim_mode {
            quote!(
                type Step<'z> = SimStep<'z>;
            )
        } else {
            quote!()
        };

        let mission_id_method = if sim_mode {
            quote! {
                fn mission_id() -> Option<&'static str> {
                    Some(#mission)
                }
            }
        } else {
            quote!()
        };

        let app_resources_thread_pools_field = if std {
            quote! { pub thread_pools: Vec<Option<Arc<ThreadPool>>>, }
        } else {
            quote!()
        };

        let config_visibility = (!static_config).then(|| quote!(pub));
        let resource_config_ty = if static_config {
            quote!(())
        } else {
            quote!(CuConfig)
        };
        let resource_config_ref = if static_config {
            quote!(&())
        } else {
            quote!(&config)
        };
        let app_resources_struct = quote! {
            pub struct AppResources {
                #config_visibility config: CuConfig,
                pub config_source: RuntimeLifecycleConfigSource,
                pub log_context: Option<(cu29::prelude::SectionContext, cu29::prelude::ApplicationMetadata)>,
                pub resources: ResourceManager,
                #app_resources_thread_pools_field
                #clock_maintenance_field
            }
        };

        let prepare_config_fn = quote! {
            #prepare_config_sig {
                let _setup_scope = ::cu29::prelude::LoggerRuntime::preparing();
                let config_filename = #config_file;

                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp init: config file {}", config_filename);
                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp init: loading config");
                #config_load_stmt
                let mut config = config;
                if #sim_mode { config.log_streaming = None; }
                #constant_override_warning
                #copperlist_count_check
                #planner_config_check
                #keyframe_logging_check
                #logstream_topology_check
                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp init: config loaded");
                if let Some(runtime) = &config.runtime {
                    #[cfg(target_os = "none")]
                    ::cu29::prelude::info!(
                        "CuApp init: rate_target_hz={}",
                        runtime.rate_target_hz.unwrap_or(0)
                    );
                } else {
                    #[cfg(target_os = "none")]
                    ::cu29::prelude::info!("CuApp init: rate_target_hz=none");
                }

                Ok((config, config_source))
            }
        };

        let prepare_resources_thread_pools_stmt = if std {
            quote! {
                let thread_pools = #mission_mod::thread_pools_instanciator(&config)?;
            }
        } else {
            quote!()
        };
        let prepare_resources_thread_pools_init = if std {
            quote! { thread_pools, }
        } else {
            quote!()
        };

        let prepare_resources_fn = quote! {
            #prepare_resources_sig {
                let _setup_scope = ::cu29::prelude::LoggerRuntime::preparing();
                let (config, config_source) = #prepare_config_call;

                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp init: building resources");
                let resources = #mission_mod::resources_instanciator(#resource_config_ref)?;
                #prepare_resources_thread_pools_stmt
                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp init: resources ready");

                Ok(AppResources {
                    config,
                    config_source,
                    log_context: None,
                    resources,
                    #prepare_resources_thread_pools_init
                    #clock_maintenance_none
                })
            }
        };

        let no_logstream_arg = (logstream_enabled || manual).then(|| quote! { None, });
        let builder_logstream_arg = (logstream_enabled || manual).then(|| quote! { self.logstream, });
        let new_with_resources_compat_fn = if sim_mode {
            quote! {
                pub fn new_with_resources<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>(
                    clock: RobotClock,
                    unified_logger: Arc<Mutex<L>>,
                    app_resources: AppResources,
                    instance_id: u32,
                    sim_callback: &mut impl FnMut(SimStep) -> SimOverride,
                ) -> CuResult<Self> {
                    Self::build_with_resources::<S, L, ::cu29::prelude::LogStream<S, L>>(
                        clock,
                        unified_logger,
                        app_resources,
                        instance_id,
                        #no_logstream_arg
                        sim_callback,
                    )
                }
            }
        } else {
            quote! {
                pub fn new_with_resources<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>(
                    clock: RobotClock,
                    unified_logger: Arc<Mutex<L>>,
                    app_resources: AppResources,
                    instance_id: u32,
                ) -> CuResult<Self> {
                    Self::build_with_resources::<S, L, ::cu29::prelude::LogStream<S, L>>(
                        clock,
                        unified_logger,
                        app_resources,
                        instance_id,
                        #no_logstream_arg
                    )
                }
            }
        };

        let close_manual = manual.then(||quote!{
            if let Some(mut tx) = self.manual_telemetry.take() { tx.close(&mut self.copper_runtime.copperlists_manager)?; }
        });
        let configure_manual = manual.then(||quote!{
            let mut copper_runtime = copper_runtime;
            if let Some(buffers) = manual_buffers {
                copper_runtime.copperlists_manager.enable_manual_output(buffers.capture_count,buffers.keyframe_count)?;
            }
        });
        let manual_init = manual.then(||quote!{manual_telemetry,});
        let build_with_resources_thread_pools_destructure = if std {
            quote! { thread_pools, }
        } else {
            quote!()
        };
        let build_with_resources_thread_pools_call = if std {
            quote! { .with_thread_pools(thread_pools) }
        } else {
            quote!()
        };
        let keyframe_record = if fixed_keyframes {
            quote!(KeyFrame<#fixed_module::InlineVec<u8, #keyframe_capacity>>)
        } else { quote!(KeyFrame) };
        let fixed_capture_init = fixed_keyframes.then(|| quote! {
            let interval = config.logging.as_ref().and_then(|l| l.keyframe_interval)
                .unwrap_or(cu29::config::DEFAULT_KEYFRAME_INTERVAL);
            let keyframe_capture = #fixed_module::FixedKeyFrameCapture::new(keyframe_sink, interval)?;
            let keyframe_sink = cu29::curuntime::NullWriteStream;
            let output_requirements = cu29::curuntime::OutputRequirements::new(
                output_requirements.completed_copperlists(), false);
        });
        let fixed_capture_field = fixed_keyframes.then(|| quote!(keyframe_capture,));
        let local_keyframe_sink_init = if local_keyframe_logging_enabled {
            quote! {
                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp new: creating keyframes stream");
                let local_keyframe_sink = cu29::prelude::stream_write_context::<#keyframe_record, S>(
                    unified_logger.clone(),
                    UnifiedLogType::FrozenTasks,
                    1024 * 1024 * 10, log_context, // 10 MiB
                )?;
                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp new: keyframes stream ready");
            }
        } else {
            quote! {
                let local_keyframe_sink = cu29::curuntime::NullWriteStream;
            }
        };
        let configured_logstream_session = (!logstream_resource_specs.is_empty()).then(|| {
            quote! {
                let logstream_session_id = ::cu29::logstream::new_session_id();
                let logstream_schema = <#mission_mod::CuStampedDataSet as ::cu29::logstream::capture::CaptureDataSet>::stream_schema();
            }
        });
        let configured_logstream_initializers = logstream_resource_specs.iter().map(|spec| {
            let index = syn::Index::from(spec.destination_index);
            let bundle_index = spec.stream.bundle_index;
            let provider_path = &spec.stream.provider_path;
            let resource_name = LitStr::new(&spec.stream.resource_name, Span::call_site());
            let transport_type = &spec.stream.transport_type;
            let transport_ident = format_ident!("__cu_logstream_transport_{}", spec.destination_index);
            let continuous_ident = format_ident!("__cu_logstream_continuous_{}", spec.destination_index);
            let recovery_ident = format_ident!("__cu_logstream_recovery_{}", spec.destination_index);
            let scheduled = if let Some(feedback) = &spec.feedback {
                let bundle = feedback.bundle_index;
                let provider = &feedback.provider_path;
                let name = LitStr::new(&feedback.resource_name, Span::call_site());
                let ty = &feedback.transport_type;
                quote! {
                    let feedback_rx: #ty = resources.take(
                        cu29::resource::ResourceKey::<()>::new(cu29::resource::BundleIndex::new(#bundle),
                            cu29::resource::resource_index_by_name::<#provider>(#name)).typed::<#ty>()
                    )?.0;
                    let (mut #continuous_ident, #recovery_ident, sender_monitor) = ::cu29::logstream::scheduled_feedback_sinks::<#mission_mod::CuStampedDataSet, _>(
                        ::cu29::logstream::SeparateFeedback { tx: #transport_ident, feedback_rx }, sender_config,
                        if clock.is_mock() { RobotClock::new() } else { clock.clone() },
                    )?;
                }
            } else {
                quote! {
                    let (mut #continuous_ident, #recovery_ident, sender_monitor) = ::cu29::logstream::scheduled_sinks::<#mission_mod::CuStampedDataSet, _>(
                        #transport_ident, sender_config,
                        if clock.is_mock() { RobotClock::new() } else { clock.clone() },
                    )?;
                }
            };
            quote! {
                let destination = &config
                    .log_streaming
                    .as_ref()
                    .expect("compiled logstream configuration is missing")
                    .destinations[#index];
                let plan = ::cu29::logstream::LogStreamPlan::resolve(destination)
                    .map_err(|error| CuError::from(error.to_string()))?;
                let mut sender_config = plan
                    .sender_config(
                        ::cu29::logstream::StreamIdentity {
                            session_id: logstream_session_id,
                            sender_id: instance_id,
                        },
                        logstream_schema.clone(),
                        log_context,
                    )
                    .map_err(|error| CuError::from(error.to_string()))?;
                sender_config.set_application_metadata(_producer_metadata.clone()).map_err(|error| CuError::from(error.to_string()))?;
                let #transport_ident: #transport_type = resources
                    .take(
                        cu29::resource::ResourceKey::<()>::new(
                            cu29::resource::BundleIndex::new(#bundle_index),
                            cu29::resource::resource_index_by_name::<#provider_path>(#resource_name),
                        )
                        .typed::<#transport_type>(),
                    )?
                    .0;
                #scheduled
                let structured_outputs = (#continuous_ident.take_structured_log_sink(), structured_outputs);
                stream_monitors.push(sender_monitor.into_runtime_monitor(&destination.id,
                    destination.link.bitrate_bps, usize::from(destination.fec.continuous.repair_every_source_symbols)));
                let #continuous_ident = if logstream_schema.reconstruction.is_empty() {
                    #continuous_ident
                } else {
                    #continuous_ident.with_payload_encoder(::cu29::logstream::capture::encode_capture_into)
                };
            }
        });
        let configured_logstream_fanouts = logstream_resource_specs.iter().map(|spec| {
            let continuous_ident =
                format_ident!("__cu_logstream_continuous_{}", spec.destination_index);
            let recovery_ident =
                format_ident!("__cu_logstream_recovery_{}", spec.destination_index);
            quote! {
                let copperlist_sink = ::cu29::fanout::StaticFanoutSink::new(
                    copperlist_sink,
                    #continuous_ident,
                );
                let keyframe_sink = ::cu29::fanout::StaticFanoutSink::new(
                    keyframe_sink,
                    #recovery_ident,
                );
            }
        });
        let configured_logstream_count = logstream_resource_specs.len();
        let copperlist_output_graph = if manual {
            quote! {
                let local_lists = config.logging.as_ref().is_none_or(|l| l.enable_task_logging);
                let local_frames = config.logging.as_ref().is_none_or(|l| l.enable_task_logging && l.enable_keyframe_logging);
                let manual_buffers = manual_destination.as_ref().map(|d| d.buffers);
                let (manual_telemetry, manual_logs) = manual_destination
                    .map(|d| d.start::<#mission_mod::CuStampedDataSet>(clock.clone(), log_context, _producer_metadata.clone()))
                    .transpose()?.unzip();
                let output_requirements = cu29::curuntime::OutputRequirements::new(local_lists || manual_telemetry.is_some(), local_frames || manual_buffers.is_some_and(|buffers| buffers.keyframe_count != 0));
                let copperlist_sink = ::cu29::fanout::OptionalWriteStream::new(local_lists.then_some(local_copperlist_sink));
                let keyframe_sink = ::cu29::fanout::OptionalWriteStream::new(local_frames.then_some(local_keyframe_sink));
            }
        } else if logstream_enabled {
            quote! {
                let local_copperlist_output_required = config
                    .logging
                    .as_ref()
                    .is_none_or(|logging| logging.enable_task_logging);
                let local_keyframe_output_required = config
                    .logging
                    .as_ref()
                    .is_none_or(|logging| {
                        logging.enable_task_logging && logging.enable_keyframe_logging
                    });
                let logstream_output_required = #configured_logstream_count != 0 || logstream.is_some();
                #[allow(unused_mut)]
                let mut resources = resources;
                let mut stream_monitors = Vec::with_capacity(#configured_logstream_count + usize::from(logstream.is_some()));
                let structured_outputs = ();
                #configured_logstream_session
                #(#configured_logstream_initializers)*
                let injected_logstream_sinks = logstream
                    .map(|destination| {
                        let (mut copperlist,keyframe,monitor) = destination.start::<#mission_mod::CuStampedDataSet>(log_context, clock.clone(), _producer_metadata.clone())?;
                        stream_monitors.extend(monitor);
                        let structured = copperlist.take_structured_log_sink();
                        Ok::<_, CuError>(((copperlist, keyframe), structured))
                    })
                    .transpose()?;
                let stream_monitors: Option<::std::sync::Arc<[cu29::monitoring::LogStreamMonitor]>> =
                    (!stream_monitors.is_empty()).then(|| stream_monitors.into());
                let (injected_logstream_sinks, injected_structured) = injected_logstream_sinks.unzip();
                let structured_outputs = (injected_structured.flatten(), structured_outputs);
                let (injected_logstream_sink, injected_logstream_keyframe_sink) = injected_logstream_sinks.unzip();
                let stream_keyframes_required = #configured_logstream_count != 0
                    || injected_logstream_keyframe_sink.as_ref().is_some_and(|sink| sink.enabled());
                let copperlist_sink = ::cu29::fanout::OptionalWriteStream::new(
                    local_copperlist_output_required.then_some(local_copperlist_sink),
                );
                let keyframe_sink = ::cu29::fanout::OptionalWriteStream::new(
                    local_keyframe_output_required.then_some(local_keyframe_sink),
                );
                #(#configured_logstream_fanouts)*
                let copperlist_sink = ::cu29::fanout::StaticFanoutSink::new(
                    copperlist_sink,
                    ::cu29::fanout::OptionalWriteStream::new(injected_logstream_sink),
                );
                let keyframe_sink = ::cu29::fanout::StaticFanoutSink::new(
                    keyframe_sink,
                    ::cu29::fanout::OptionalWriteStream::new(injected_logstream_keyframe_sink),
                );
                let output_requirements = cu29::curuntime::OutputRequirements::new(
                    local_copperlist_output_required || logstream_output_required,
                    local_keyframe_output_required || stream_keyframes_required,
                );
            }
        } else {
            quote! {
                // Downstream record demand is independent from local logging.
                let local_copperlist_output_required = config
                    .logging
                    .as_ref()
                    .is_none_or(|logging| logging.enable_task_logging);
                let local_keyframe_output_required = config
                    .logging
                    .as_ref()
                    .is_none_or(|logging| {
                        logging.enable_task_logging && logging.enable_keyframe_logging
                    });
                let output_requirements = cu29::curuntime::OutputRequirements::new(
                    local_copperlist_output_required,
                    local_keyframe_output_required,
                );
                let copperlist_sink = local_copperlist_sink;
                let keyframe_sink = local_keyframe_sink;
            }
        };

        let monitor_instanciator = if logstream_enabled {
            quote! { |config: &CuConfig, metadata: cu29::monitoring::CuMonitoringMetadata, runtime: cu29::monitoring::CuMonitoringRuntime| {
                let runtime = match &stream_monitors {
                    Some(streams) => runtime.with_log_streams(streams.clone()),
                    None => runtime,
                };
                #mission_mod::monitor_instanciator(config, metadata, runtime)
            } }
        } else {
            quote! { #mission_mod::monitor_instanciator }
        };

        let local_structured_logger_init = quote! {
            let local_structured_log_sink = ::cu29::prelude::LogStream::with_context(
                ::cu29::prelude::UnifiedLogType::StructuredLogLine,
                unified_logger.clone(), 4096 * 10, log_context,
            )?;
        };
        let buffered_structured = std && cfg!(feature = "async-cl-io");
        let bind_log_io = std.then(|| quote! {
            let mut storage = ::cu29::prelude::io_stats::StorageProfile::default();
            storage.sustained_write_bytes_per_second = config.logging.as_ref()
                .and_then(|logging| logging.sustained_write_rate());
            let log_io = unified_logger.lock()
                .map_err(|_| CuError::from("Logger mutex poisoned"))?
                .monitor_io(&clock, &storage);
        });
        let local_only = if manual { quote!(manual_telemetry.is_none()) } else if logstream_enabled {quote!(!logstream_output_required)} else {quote!(true)};
        let log_io_builder = std.then(|| quote!(.with_local_log_io(log_io,#local_only)));
        let buffered_builder = buffered_structured.then(|| quote!(.with_structured_log(structured_worker)));
        let (early_structured_logger_init, late_structured_logger_init) = if buffered_structured {
            let observe_record = if logstream_enabled {
                quote! {
                    {
                        use ::cu29::logstream::structured::StructuredLogOutput;
                        let mut outputs = structured_outputs;
                        move |bytes: &[u8]| {
                            if logstream_output_required {
                                outputs.begin();
                                outputs.write(bytes);
                                outputs.finish(true);
                            }
                        }
                    }
                }
            } else {
                quote!(|_: &[u8]| {})
            };
            let init = quote! {
                #local_structured_logger_init
                let structured_worker = ::cu29::curuntime::BufferedStructuredLog::new(
                    local_structured_log_sink, #observe_record,
                );
                let logger_runtime = ::cu29::prelude::LoggerRuntime::init(
                    clock.clone(), structured_worker.clone(), None::<::cu29::prelude::NullLog>,
                );
            };
            if logstream_enabled { (quote! {}, init) } else { (init, quote! {}) }
        } else if manual {
            (quote!{}, quote!{
                #local_structured_logger_init
                let logger_runtime = if let Some(output) = manual_logs {
                    ::cu29::prelude::LoggerRuntime::init(clock.clone(), ::cu29::logstream::StructuredLogStream::new(local_structured_log_sink,output), None::<::cu29::prelude::NullLog>)
                } else {
                    ::cu29::prelude::LoggerRuntime::init(clock.clone(),local_structured_log_sink,None::<::cu29::prelude::NullLog>)
                };
            })
        } else if logstream_enabled {
            (
                quote! {},
                quote! {
                    #local_structured_logger_init
                    let logger_runtime = if logstream_output_required {
                        ::cu29::prelude::LoggerRuntime::init(
                            clock.clone(),
                            ::cu29::logstream::StructuredLogStream::new(local_structured_log_sink, structured_outputs),
                            None::<::cu29::prelude::NullLog>,
                        )
                    } else {
                        ::cu29::prelude::LoggerRuntime::init(clock.clone(), local_structured_log_sink, None::<::cu29::prelude::NullLog>)
                    };
                },
            )
        } else {
            (
                quote! {
                    #local_structured_logger_init
                    let logger_runtime = ::cu29::prelude::LoggerRuntime::init(
                        clock.clone(), local_structured_log_sink, None::<::cu29::prelude::NullLog>,
                    );
                },
                quote! {},
            )
        };

        let topology_factory = if cfg!(feature = "static-config") {
            if monitor_configs.is_empty() {
                quote!(.with_topology(|_, _| Ok(Default::default())))
            } else {
                match static_config::topology(&copper_config, mission) {
                    Ok(topology) => quote!(.with_topology(|_, _| Ok(#topology))),
                    Err(error) => return return_error(error.to_string()),
                }
            }
        } else {
            quote!()
        };
        let register_codecs = if static_config {
            quote!(#mission_mod::CuStampedDataSet::reset_static_codecs();)
        } else {
            quote! {
                let effective_config_ron = config.serialize_ron()?;
                ::cu29::logcodec::set_effective_config_ron::<super::#mission_mod::CuStampedDataSet>(&effective_config_ron);
            }
        };
        let reject_delayed_overrides = if static_config {
            quote! {}
        } else if culist_schedule.reservation_horizon == 0 {
            quote! {
                if config.get_graph(Some(#mission))?.has_delayed_delivery() {
                    return Err(CuError::from("Connection delivery differs from the compiled mission"));
                }
            }
        } else {
            let expected = graph.edges().map(|edge| {
                let (src, dst, msg) = (&edge.src, &edge.dst, &edge.msg);
                let channel = |s: &Option<String>| match s {
                    Some(s) => quote! { Some(#s) },
                    None => quote! { None },
                };
                let src_channel = channel(&edge.src_channel);
                let dst_channel = channel(&edge.dst_channel);
                quote! { (#src, #dst, #msg, #src_channel, #dst_channel) }
            });
            let plan = &selected_plan.missions[mission];
            let offsets = plan.delivery_offsets.iter().map(|(edge, d)| quote! { (#edge, #d) });
            quote! {
                let graph = config.get_graph(Some(#mission))?;
                if !graph.edges().map(|e| (e.src.as_str(), e.dst.as_str(), e.msg.as_str(),
                    e.src_channel.as_deref(), e.dst_channel.as_deref())).eq([#(#expected),*]) ||
                    !cu29::planner::CuPlan::from_config(&config)?.missions[#mission].delivery_offsets
                        .iter().map(|(&e, &d)| (e,d)).eq([#(#offsets),*]) {
                    return Err(CuError::from("Connection delivery differs from the compiled mission"));
                }
            }
        };
        let build_with_resources_fn = quote! {
            #optimize_setup
            #build_with_resources_sig {
                let _setup_scope = ::cu29::prelude::LoggerRuntime::preparing();
                let AppResources {
                    config,
                    config_source,
                    log_context,
                    resources,
                    #clock_maintenance_destructure
                    #build_with_resources_thread_pools_destructure
                } = app_resources;

                #[allow(unused_mut)]
                let mut resources = resources;
                #clock_maintenance_compat
                #reject_delayed_overrides
                let (log_context, _producer_metadata) = match log_context {
                    Some(context) => context,
                    None => Self::prepare_log_metadata::<S, L>(&unified_logger, &config, instance_id, true)?,
                };
                #early_structured_logger_init

                // For simple cases we can say the section is just a bunch of Copper Lists.
                // But we can now have allocations outside of it so we can override it from the config.
                let mut default_section_size = size_of::<super::#mission_mod::CuList>() * 64;
                // Check if there is a logging configuration with section_size_mib
                if let Some(section_size_mib) = config.logging.as_ref().and_then(|l| l.section_size_mib) {
                    // Convert MiB to bytes
                    default_section_size = section_size_mib as usize * 1024usize * 1024usize;
                }
                #[cfg(target_os = "none")]
                ::cu29::prelude::info!(
                    "CuApp new: copperlist section size={}",
                    default_section_size
                );
                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp new: creating copperlist stream");
                let local_copperlist_sink = Local::open(&unified_logger, default_section_size, log_context)?;
                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp new: copperlist stream ready");

                #local_keyframe_sink_init

                #copperlist_output_graph
                #fixed_capture_init
                #late_structured_logger_init
                let _log_scope = logger_runtime.enter();

                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp new: creating runtime lifecycle stream");
                #register_codecs
                let mut local_lifecycle_sink = cu29::prelude::stream_write_context::<RuntimeLifecycleRecord, S>(
                    unified_logger.clone(), UnifiedLogType::RuntimeLifecycle, 4096, log_context,
                )?;

                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp new: building runtime");
                #bind_log_io
                let copper_runtime = CuRuntimeBuilder::<#mission_mod::#tasks_type, #mission_mod::CuBridges, #mission_mod::CuStampedDataSet, #monitor_type, #copperlist_count_tokens, _, _, _, _, _>::new(
                    clock,
                    &config,
                    #mission,
                    CuRuntimeParts::new(
                        #static_task_config_arg
                        #mission_mod::#tasks_instanciator_fn,
                        #mission_mod::MONITORED_COMPONENTS,
                        #mission_mod::CULIST_COMPONENT_MAPPING,
                        #parallel_rt_metadata_arg
                        #monitor_instanciator,
                        #mission_mod::bridges_instanciator,
                    ) #topology_factory,
                    copperlist_sink,
                    keyframe_sink,
                    output_requirements,
                )
                #log_io_builder
                #buffered_builder
                .with_subsystem(#application_name::subsystem())
                .with_instance_id(instance_id)
                .with_resources(resources)
                #build_with_resources_thread_pools_call
                .build()?;
                #[cfg(target_os = "none")]
                ::cu29::prelude::info!("CuApp new: runtime built");

                local_lifecycle_sink.log(&RuntimeLifecycleRecord {
                    timestamp: copper_runtime.clock_ref().now(),
                    event: RuntimeLifecycleEvent::Instantiated { config_source },
                })?;
                #configure_manual
                let application = Ok(#application_name {
                    #manual_init
                    #live_init
                    copper_runtime,
                    #fixed_capture_field
                    #clock_maintenance_init
                    #replay_clock_init
                    runtime_lifecycle_sink: Some(Box::new(local_lifecycle_sink)),
                    lifecycle_running: false,
                    shutdown_completed: false,
                    stop_reason: cu29::curuntime::RuntimeStopReason::Requested,
                    logger_runtime,
                });

                #sim_callback_on_new

                application
            }
        };

        let metadata_log_lock = if std {
            quote! { let mut logger = logger.lock().map_err(|_| CuError::from("Logger mutex poisoned"))?; }
        } else { quote! { let mut logger = logger.lock(); } };
        let seal_metadata = if cfg!(feature = "self-describing-logs") {
            let modules = mission_names.iter().map(|name| parse_str::<Ident>(name).unwrap()).collect::<Vec<_>>();
            let layout = if cfg!(feature = "flat-copperlist-encoding") { quote! { Flat } } else { quote! { Compact } };
            quote! {
                if let Some(error) = [#(super::#modules::VALUE_DECODE_CATALOG_ERROR),*].into_iter().flatten().next() {
                    return Err(CuError::from(error));
                }
                let catalog = cu29::catalog_stream::CatalogDescription {
                    layout: cu29::prelude::ValueDecodeCatalogLayout::#layout,
                    missions: &[#(super::#modules::VALUE_DECODE_CATALOG_MISSION),*],
                };
                logger.seal_metadata(metadata, Some(&cu29::prelude::CompressedCatalog(&catalog)))?;
            }
        } else { quote! { logger.seal_metadata::<()>(metadata, None)?; } };
        let app_inherent_impl = quote! {
            impl #application_name {
                #stop_components
                const SUBSYSTEM: cu29::prelude::app::Subsystem =
                    cu29::prelude::app::Subsystem::new(#subsystem_id_tokens, #subsystem_code_literal);

                #[inline]
                pub fn subsystem() -> cu29::prelude::app::Subsystem {
                    Self::SUBSYSTEM
                }

                #[doc(hidden)]
                fn application_log_metadata(effective_config_ron: String) -> cu29::prelude::ApplicationMetadata {
                    cu29::prelude::ApplicationMetadata {
                        app_type: stringify!(#application_name).to_string(),
                        app_name: env!("CARGO_PKG_NAME").to_string(),
                        app_version: env!("CARGO_PKG_VERSION").to_string(),
                        git_commit: #git_commit_tokens,
                        git_dirty: #git_dirty_tokens,
                        subsystem_id: Self::subsystem().id().map(str::to_string),
                        subsystem_code: Self::subsystem().code(),
                        effective_config_ron,
                        missions: vec![#(#mission_names.to_string()),*],
                    }
                }

                #[doc(hidden)]
                fn seal_log_metadata<S: SectionStorage, L: UnifiedLogWrite<S>>(
                    logger: &mut L, metadata: &cu29::prelude::ApplicationMetadata,
                ) -> CuResult<()> {
                    #seal_metadata
                    Ok(())
                }

                #[doc(hidden)]
                fn prepare_log_metadata<S: SectionStorage, L: UnifiedLogWrite<S>>(
                    logger: &Arc<Mutex<L>>,
                    config: &CuConfig,
                    instance_id: u32,
                    save_effective_config: bool,
                ) -> CuResult<(cu29::prelude::SectionContext, cu29::prelude::ApplicationMetadata)> {
                    let effective_config_ron = if !#static_config && save_effective_config {
                        config.serialize_ron()?
                    } else {
                        String::new()
                    };
                    let metadata = Self::application_log_metadata(effective_config_ron);
                    #metadata_log_lock
                    Self::seal_log_metadata::<S, L>(&mut *logger, &metadata)?;
                    Ok((logger.construction_context(instance_id, #mission_index)?, metadata))
                }

                pub fn original_config() -> String {
                    #copper_config_content.to_string()
                }

                pub fn register_reflect_types(registry: &mut cu29::reflect::TypeRegistry) {
                    #(#task_debug_state_registration_calls)*
                    #(#reflect_type_registration_calls)*
                }

                /// Returns a clone of the runtime clock handle.
                #[inline]
                pub fn clock(&self) -> cu29::clock::RobotClock {
                    self.copper_runtime.clock()
                }

                /// Log one runtime lifecycle event with the current runtime timestamp.
                pub fn log_runtime_lifecycle_event(
                    &mut self,
                    event: RuntimeLifecycleEvent,
                ) -> CuResult<()> {
                    self.record_lifecycle_event(event).map(drop)
                }

                fn record_lifecycle_event(&mut self,event:RuntimeLifecycleEvent) -> CuResult<RuntimeLifecycleRecord> {
                    let timestamp = self.copper_runtime.clock_ref().now();
                    let Some(sink) = self.runtime_lifecycle_sink.as_mut() else {
                        return Err(CuError::from("Runtime lifecycle stream is not initialized"));
                    };
                    let record = RuntimeLifecycleRecord { timestamp, event };
                    sink.log(&record)?;
                    Ok(record)
                }

                /// Select the typed reason for this construction's next successful stop.
                pub fn set_stop_reason(&mut self, reason: cu29::curuntime::RuntimeStopReason) { self.stop_reason = reason; }

                /// Drain and close this construction after a successful stop.
                pub fn log_shutdown_completed(&mut self) -> CuResult<()> {
                    if self.lifecycle_running { return Err(CuError::from("Stop the application before completing shutdown")); }
                    if self.shutdown_completed { return Ok(()); }
                    #close_manual
                    let cl_close = self.copper_runtime.copperlists_manager.close_output();
                    let kf_close = #keyframe_close;
                    let logs_flush = self.logger_runtime.try_flush();
                    cu29::curuntime::combine_output_results(cl_close, cu29::curuntime::combine_output_results(kf_close, logs_flush))?;
                    self.log_runtime_lifecycle_event(RuntimeLifecycleEvent::ShutdownCompleted)?;
                    self.shutdown_completed = true;
                    self.runtime_lifecycle_sink.take();
                    Ok(())
                }

                #prepare_config_fn
                #prepare_resources_compat_fn
                #prepare_resources_fn
                #init_resources_compat_fn
                #new_with_resources_compat_fn
                #build_with_resources_fn

                /// Inspect task state between iterations without taking over the lifecycle.
                #[inline]
                pub fn tasks(&self) -> &#mission_mod::#tasks_type {
                    &self.copper_runtime.tasks
                }

                /// Mutable access to the underlying runtime (used by tools such as deterministic re-sim).
                #[inline]
                pub fn copper_runtime_mut(&mut self) -> &mut CuRuntime<#mission_mod::#tasks_type, #mission_mod::CuBridges, #mission_mod::CuStampedDataSet, #monitor_type, #copperlist_count_tokens> {
                    &mut self.copper_runtime
                }
            }
        };

        let app_metadata_impl = quote! {
            impl cu29::prelude::app::CuSubsystemMetadata for #application_name {
                fn subsystem() -> cu29::prelude::app::Subsystem {
                    #application_name::subsystem()
                }
            }
        };

        let app_output_impl = std.then(|| quote! {
            impl cu29::prelude::app::CuApplicationOutput for #application_name {
                fn wait_for_output(&mut self) -> CuResult<()> {
                    self.copper_runtime.copperlists_manager.finish_pending()
                }
            }
        });

        let app_reflect_impl = quote! {
            impl cu29::reflect::ReflectTaskIntrospection for #application_name {
                fn reflect_task(&self, task_id: &str) -> Option<&dyn cu29::reflect::Reflect> {
                    match task_id {
                        #(#task_reflect_read_arms)*
                        _ => None,
                    }
                }

                fn reflect_task_mut(
                    &mut self,
                    task_id: &str,
                ) -> Option<&mut dyn cu29::reflect::Reflect> {
                    match task_id {
                        #(#task_reflect_write_arms)*
                        _ => None,
                    }
                }

                fn register_reflect_types(registry: &mut cu29::reflect::TypeRegistry) {
                    #application_name::register_reflect_types(registry);
                }

                fn debug_state_type_path(task_id: &str) -> Option<&'static str> {
                    match task_id {
                        #(#task_debug_state_type_path_arms)*
                        _ => None,
                    }
                }

                fn with_debug_state<R>(
                    &self,
                    task_id: &str,
                    f: impl FnOnce(&dyn cu29::reflect::Reflect) -> R,
                ) -> Option<R> {
                    match task_id {
                        #(#task_debug_state_read_arms)*
                        _ => None,
                    }
                }
            }
        };

        // Use the process binding generator so port ordering and absent mission
        // inputs agree with execution. Only synchronous transform tasks opt in.
        let mut represented_types = Vec::new();
        let mut represented_tasks = Vec::new();
        for unit in &culist_plan.steps {
            let CuExecutionUnit::Step(step) = unit else {
                continue;
            };
            let ExecutionEntityKind::Task { task_index: i } =
                &culist_exec_entities[step.node_id as usize].kind
            else {
                continue;
            };
            let i = *i;
            if step.task_type != CuTaskType::Regular
                || task_specs.background_flags[i]
                || task_specs.anytime_configs[i].is_some()
            {
                continue;
            }
            let id = &task_specs.ids[i];
            let ty = &runtime_task_types[i];
            let task_trait = task_trait_for_specs(&task_specs, i);
            let index = syn::Index::from(i);
            let value = distributed_selected.then(|| quote!(.value));
            let GeneratedTaskInput { setup, expr } = generate_task_input_binding(
                step, mission.as_str(), &output_pack_sizes, &task_input_layouts,
            );
            let output = int2sliceindex(step.output_msg_pack.as_ref().expect("regular task output").culist_index);
            let hook = quote!(<#ty as #task_trait>::task_representation());
            represented_types.push(quote! {
                #id => #hook.map(|_| core::any::type_name::<#ty>()),
            });
            represented_tasks.push(quote! {
                #id => {
                    #setup
                    let compose = #hook.ok_or("task has no representation")?;
                    compose(&self.copper_runtime.tasks.#index #value, #expr, &msgs.#output)?.snapshot(context)
                }
            });
        }
        let app_runtime_copperlist_impl = quote! {
            impl cu29::app::CurrentRuntimeCopperList<#mission_mod::CuStampedDataSet>
                for #application_name
            {
                cu29::app::__cu_debug_methods! {
                    fn represented_task_type(task_id: &str) -> Option<&'static str> {
                        match task_id {
                            #(#represented_types)*
                            _ => None,
                        }
                    }
                    fn represent_task(&self, task_id: &str, messages: &#mission_mod::CuStampedDataSet,
                        context: &cu29::app::DebugRepresentationContext<'_>,
                    ) -> cu29::prelude::CuResult<cu29::app::CompositionSnapshot> {
                        #[allow(unused_variables)]
                        let msgs = &messages.0;
                        #[allow(unused_macros)]
                        macro_rules! __cu_input {
                            #serial_reads
                            ($field:tt) => { &msgs.$field };
                            ($field:tt, $port:tt) => { &msgs.$field.$port };
                        }
                        match task_id {
                            #(#represented_tasks)*
                            _ => Err("unknown task representation".into()),
                        }
                    }
                }

                fn current_runtime_copperlist_bytes(&self) -> Option<&[u8]> {
                    self.copper_runtime.copperlists_manager.last_completed_encoded()
                }

                fn set_current_runtime_copperlist_bytes(
                    &mut self,
                    snapshot: Option<Vec<u8>>,
                ) {
                    self.copper_runtime
                        .copperlists_manager
                        .set_last_completed_encoded(snapshot);
                }
            }
        };

        #[cfg(feature = "std")]
        #[cfg(feature = "macro_debug")]
        eprintln!("[build result]");
        let application_impl = quote! {
            #managed_impl
            #app_impl_decl {
                #simstep_type_decl

                fn get_original_config() -> String {
                    Self::original_config()
                }

                #mission_id_method

                #run_methods
            }
        };

        let restore_clock_sync_method = clock_sync_enabled.then(|| quote! {
            fn restore_clock_sync(&mut self, record: ::cu29::clock_sync::ClockSyncRecord) -> CuResult<()> {
                let clock = self.copper_runtime.clock();
                if let Some(sync) = &mut self.replay_clock_sync {
                    sync.restore(record.snapshot).map_err(|error| CuError::new_with_cause("Replay clock restore failed", error))?;
                } else {
                    self.replay_clock_sync = Some(::cu29::clock::sync::ClockSync::from_snapshot(&clock, record.snapshot)
                        .map_err(|error| CuError::new_with_cause("Replay clock attach failed", error))?);
                }
                Ok(())
            }
            fn set_recorded_clock_time(&mut self, clock_mock: &RobotClockMock, timestamp: CuTime) -> CuResult<()> {
                if let Some(sync) = &mut self.replay_clock_sync {
                    sync.set_replay_time(clock_mock, timestamp).map_err(|error| CuError::new_with_cause("Replay clock time failed", error))?;
                } else { clock_mock.set_value(timestamp.as_nanos()); }
                Ok(())
            }
        });
        let replay_set_clock = if clock_sync_enabled {
            quote! {
                if let Some(sync) = &mut self.replay_clock_sync {
                    sync.set_replay_time(clock_mock, timestamp).map_err(|error| CuError::new_with_cause("Replay clock time failed", error))?;
                } else { clock_mock.set_value(timestamp.as_nanos()); }
            }
        } else { quote! { clock_mock.set_value(timestamp.as_nanos()); } };

        let recorded_replay_app_impl = if sim_mode {
            Some(quote! {
                impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>
                    CuRecordedReplayApplication<S, L> for #application_name
                {
                    type RecordedDataSet = #mission_mod::CuStampedDataSet;
                    #restore_clock_sync_method

                    #[allow(deprecated)] // replays via the deprecated raw iteration on purpose
                    fn replay_recorded_copperlist(
                        &mut self,
                        clock_mock: &RobotClockMock,
                        copperlist: &CopperList<Self::RecordedDataSet>,
                        keyframe: Option<&KeyFrame>,
                    ) -> CuResult<()> {
                        cu29::continuity::validate_replay_continuity(
                            self.copper_runtime_mut().copperlists_manager.next_cl_id(),
                            copperlist.id,
                            keyframe.map(|frame| frame.culistid),
                        )?;
                        let timestamp = if let Some(keyframe) = keyframe {
                            if !self.copper_runtime_mut().captures_keyframe(copperlist.id) {
                                return Err(CuError::from(format!(
                                    "CopperList {} is not configured to capture a keyframe in this runtime",
                                    copperlist.id
                                )));
                            }
                            keyframe.timestamp
                        } else {
                            cu29::simulation::recorded_copperlist_timestamp(copperlist)
                                .ok_or_else(|| CuError::from(format!(
                                    "Recorded copperlist {} has no process_time.start timestamps",
                                    copperlist.id
                                )))?
                        };
                        // Recorded replay runs offline. Drain the previous output
                        // and align allocation only after validating this boundary.
                        self.copper_runtime_mut().copperlists_manager
                            .prepare_recorded_replay(copperlist.id)?;
                        if let Some(keyframe) = keyframe {
                            self.copper_runtime_mut().set_forced_keyframe_timestamp(timestamp);
                            self.copper_runtime_mut().lock_keyframe(keyframe);
                        }
                        #replay_set_clock

                        let mut sim_callback = |step: SimStep<'_>| -> SimOverride {
                            #mission_mod::recorded_replay_step(step, copperlist)
                        };
                        <Self as CuSimApplication<S, L>>::run_one_iteration(self, &mut sim_callback)
                    }
                }
            })
        } else {
            None
        };

        let replay_override = if static_config {
            quote! {if config_override.is_some() {return Err("Runtime overrides are disabled by static-config".into());}}
        } else {
            quote! {
                let builder = if let Some(config_override) = config_override {
                    builder.with_config(config_override)
                } else {
                    builder
                };
            }
        };
        let distributed_replay_app_impl = if sim_mode {
            Some(quote! {
                impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>
                    cu29::prelude::app::CuDistributedReplayApplication<S, L> for #application_name
                {
                    fn build_distributed_replay(
                        clock: cu29::clock::RobotClock,
                        unified_logger: std::sync::Arc<std::sync::Mutex<L>>,
                        instance_id: u32,
                        config_override: Option<cu29::config::CuConfig>,
                    ) -> CuResult<Self> {
                        let mut noop =
                            |_step: SimStep<'_>| cu29::simulation::SimOverride::ExecuteByRuntime;
                        let builder = Self::builder()
                            .with_logger::<S, L>(unified_logger)
                            .with_clock(clock)
                            .with_instance_id(instance_id);
                        #replay_override
                        builder.with_sim_callback(&mut noop).build_impl()
                    }
                }
            })
        } else {
            None
        };

        let (builder_build_thread_pools_stmt, builder_build_thread_pools_init) = if std {
            (
                quote! {
                    let thread_pools = #mission_mod::thread_pools_instanciator(&config)?;
                },
                quote! { thread_pools, },
            )
        } else {
            (quote!(), quote!())
        };

        let builder_prepare_config_call = if std {
            quote! { #application_name::prepare_config(self.instance_id, self.config_override)? }
        } else {
            quote! {{
                let _ = self.config_override;
                #application_name::prepare_config()?
            }}
        };

        let builder_with_config_method = if std && !static_config {
            Some(quote! {
                #[allow(dead_code)]
                pub fn with_config(mut self, config_override: CuConfig) -> Self {
                    self.config_override = Some(config_override);
                    self
                }
            })
        } else {
            None
        };

        let builder_default_clock = if std && !clock_sync_enabled {
            quote! { Some(RobotClock::default()) }
        } else {
            quote! { None }
        };

        let builder_clock_reference_field = clock_sync_enabled.then(|| quote! {
            clock_reference: Option<(Box<dyn ::cu29::clock_sync::ClockReference>, ::cu29::clock_sync::MaintenanceConfig)>,
        });
        let builder_clock_reference_none = clock_sync_enabled.then(|| quote! { clock_reference: None, });
        let builder_clock_reference_copy = clock_sync_enabled.then(|| quote! { clock_reference: self.clock_reference, });
        let builder_with_clock_reference = clock_sync_enabled.then(|| quote! {
            /// Selects an explicit parent and required timing/error bounds.
            pub fn with_clock_reference<P: ::cu29::clock_sync::ClockReference>(mut self, reference: P, config: ::cu29::clock_sync::MaintenanceConfig) -> Self {
                self.clock_reference = Some((Box::new(reference), config)); self
            }
        });
        let builder_clock_setup = if clock_sync_enabled {
            let no_parent_clock = if std { quote! { RobotClock::new() } } else {
                quote! { return Err(CuError::from("Clock missing from builder and reference provider")) }
            };
            if sim_mode {
                quote! { let clock = self.clock.unwrap_or_else(|| RobotClock::mock().0); let clock_maintenance = None; }
            } else {
                quote! {
                    if self.clock_reference.is_some() && config.runtime.as_ref().and_then(|r| r.clock_sync_config()).is_some() {
                        return Err(CuError::from("Injected clock reference conflicts with runtime.clock.parent"));
                    }
                    let selected = match self.clock_reference {
                        Some(parent) => Some(parent),
                        None => #mission_mod::clock_reference_instanciator(&config, &mut resources)?,
                    };
                    if selected.is_some() && config.planner_kind() == ::cu29::config::PlannerKind::Pipeline {
                        return Err(CuError::from("Clock synchronization requires the Serial planner"));
                    }
                    let clock = match self.clock {
                        Some(clock) => clock,
                        None => match &selected { Some((reference, _)) => reference.create_clock()?, None => { #no_parent_clock } },
                    };
                    let clock_maintenance = selected.map(|(reference, settings)| ::cu29::clock_sync::ClockMaintenance::new(reference, clock.clone(), settings)).transpose()?;
                }
            }
        } else {
            quote! { let clock = self.clock.ok_or(CuError::from("Clock missing from builder"))?; }
        };

        let builder_logstream_field = if manual { Some(quote!{logstream: Option<::cu29::logstream::manual::ManualDestination>,}) } else { logstream_enabled.then(|| {
            quote! {
                logstream: Option<::cu29::logstream::TelemetryDestination>,
            }
        })
        };
        let builder_logstream_init = (logstream_enabled || manual).then(|| quote! { logstream: None, });
        let builder_logstream_copy =
            (logstream_enabled || manual).then(|| quote! { logstream: self.logstream, });
        let builder_with_logstream_method = if manual {Some(quote!{
            /// Send native telemetry after each completed iteration. Supply a unique session ID for each boot.
            pub fn with_telemetry_tx<T: ::cu29::logstream::protocol::CuTelemetryTx+'static>(mut self,
                session_id:[u8;16], make_tx: impl FnOnce(::cu29::clock::RobotClock)->CuResult<T>+Send+'static,
                buffers: ::cu29::logstream::TelemetryBufferConfig) -> Self {
                self.logstream=Some(::cu29::logstream::manual::ManualDestination{session_id,buffers,make_tx:Box::new(move |clock|Ok(Box::new(make_tx(clock)?)))});
                self
            }
        })} else {logstream_enabled.then(|| {
            quote! {
                /// Stream native records through a custom protocol on a bounded sender worker.
                /// Buffer counts and record sizes bound the shared telemetry inbox.
                /// The factory receives the same transport clock the worker uses for deadlines.
                pub fn with_telemetry_tx<T>(
                    mut self,
                    make_tx: impl FnOnce(::cu29::clock::RobotClock) -> CuResult<T> + Send + 'static,
                    buffers: ::cu29::logstream::TelemetryBufferConfig,
                ) -> Self
                where
                    T: ::cu29::logstream::protocol::CuTelemetryTx + 'static,
                {
                    self.logstream = Some(::cu29::logstream::TelemetryDestination::Native {
                        make_tx: Box::new(move |clock| Ok(Box::new(make_tx(clock)?))),
                        buffers,
                    });
                    self
                }
                /// Adds a nonblocking CopperList plus keyframe/recovery point packet resource.
                ///
                /// One sender worker owns the endpoint and schedules both semantic lanes
                /// against the same budget. Physical pacing uses a running RobotClock,
                /// even when the application's clock is mocked.
                pub fn with_logstream<T>(
                    mut self,
                    transport: T,
                    config: ::cu29::logstream::LogStreamSenderConfig,
                ) -> Self
                where
                    T: ::cu29::logstream::CuStreamTx + 'static,
                {
                    self.logstream = Some(::cu29::logstream::TelemetryDestination::Fec(Box::new(transport),Box::new(config)));
                    self
                }
            }
        })};

        // Store the selected constructor so changing the resource factory preserves it.
        // The local encoder appears in the binary only if a builder selects it.
        let sim_callback_type = sim_mode.then(|| quote! { &mut F, });
        let build_runtime_field = quote! {
            build_runtime: fn(RobotClock, Arc<Mutex<L>>, AppResources, u32, #build_with_resources_logstream_param #sim_callback_type) -> CuResult<#application_name>,
        };
        let (
            builder_struct,
            builder_impl,
            builder_ctor,
            builder_log_path_generics,
            builder_sim_callback_method,
            builder_build_sim_callback_arg,
        ) = if sim_mode {
            (
                quote! {
                    #[allow(dead_code)]
                    pub struct #builder_name<'a, F, S, L, R>
                    where
                        S: SectionStorage + 'static,
                        L: UnifiedLogWrite<S> + 'static,
                        R: FnOnce(&#resource_config_ty) -> CuResult<ResourceManager>,
                        F: FnMut(SimStep) -> SimOverride,
                    {
                        clock: Option<RobotClock>,
                        unified_logger: Arc<Mutex<L>>,
                        instance_id: u32,
                        config_override: Option<CuConfig>,
                        save_effective_config: bool,
                        resources_factory: R,
                        sim_callback: Option<&'a mut F>,
                        #builder_logstream_field
                        #builder_clock_reference_field
                        #build_runtime_field
                        _storage: core::marker::PhantomData<S>,
                    }
                },
                quote! {
                    impl<'a, F, S, L, R> #builder_name<'a, F, S, L, R>
                    where
                        S: SectionStorage + 'static,
                        L: UnifiedLogWrite<S> + 'static,
                        R: FnOnce(&#resource_config_ty) -> CuResult<ResourceManager>,
                        F: FnMut(SimStep) -> SimOverride,
                },
                quote! {
                    #[allow(dead_code)]
                    pub fn builder<'a, F>() -> #builder_name<'a, F, cu29::prelude::NoopSectionStorage, cu29::prelude::NoopLogger, fn(&#resource_config_ty) -> CuResult<ResourceManager>>
                    where
                        F: FnMut(SimStep) -> SimOverride,
                    {
                        #builder_name {
                            clock: #builder_default_clock,
                            unified_logger: Arc::new(Mutex::new(cu29::prelude::NoopLogger::new())),
                            instance_id: 0,
                            config_override: None,
                            save_effective_config: true,
                            resources_factory: #mission_mod::resources_instanciator as fn(&#resource_config_ty) -> CuResult<ResourceManager>,
                            sim_callback: None,
                            #builder_logstream_init
                            #builder_clock_reference_none
                            build_runtime: #application_name::build_with_resources::<_, _, ::cu29::curuntime::NullWriteStream>,
                            _storage: core::marker::PhantomData,
                        }
                    }
                },
                quote! {'a, F, MmapSectionStorage, UnifiedLoggerWrite, R},
                Some(quote! {
                    #[allow(dead_code)]
                    pub fn with_sim_callback(mut self, sim_callback: &'a mut F) -> Self {
                        self.sim_callback = Some(sim_callback);
                        self
                    }
                }),
                Some(quote! {
                    self.sim_callback
                        .ok_or(CuError::from("Sim callback missing from builder"))?,
                }),
            )
        } else {
            (
                quote! {
                    #[allow(dead_code)]
                    pub struct #builder_name<S, L, R>
                    where
                        S: SectionStorage + 'static,
                        L: UnifiedLogWrite<S> + 'static,
                        R: FnOnce(&#resource_config_ty) -> CuResult<ResourceManager>,
                    {
                        clock: Option<RobotClock>,
                        unified_logger: Arc<Mutex<L>>,
                        instance_id: u32,
                        config_override: Option<CuConfig>,
                        save_effective_config: bool,
                        resources_factory: R,
                        #builder_logstream_field
                        #builder_clock_reference_field
                        #build_runtime_field
                        _storage: core::marker::PhantomData<S>,
                    }
                },
                quote! {
                    impl<S, L, R> #builder_name<S, L, R>
                    where
                        S: SectionStorage + 'static,
                        L: UnifiedLogWrite<S> + 'static,
                        R: FnOnce(&#resource_config_ty) -> CuResult<ResourceManager>,
                },
                quote! {
                    #[allow(dead_code)]
                    pub fn builder() -> #builder_name<cu29::prelude::NoopSectionStorage, cu29::prelude::NoopLogger, fn(&#resource_config_ty) -> CuResult<ResourceManager>> {
                        #builder_name {
                            clock: #builder_default_clock,
                            unified_logger: Arc::new(Mutex::new(cu29::prelude::NoopLogger::new())),
                            instance_id: 0,
                            config_override: None,
                            save_effective_config: true,
                            resources_factory: #mission_mod::resources_instanciator as fn(&#resource_config_ty) -> CuResult<ResourceManager>,
                            #builder_logstream_init
                            #builder_clock_reference_none
                            build_runtime: #application_name::build_with_resources::<_, _, ::cu29::curuntime::NullWriteStream>,
                            _storage: core::marker::PhantomData,
                        }
                    }
                },
                quote! {MmapSectionStorage, UnifiedLoggerWrite, R},
                None,
                None,
            )
        };

        let builder_with_logger_generics = if sim_mode {
            quote! {'a, F, S2, L2, R}
        } else {
            quote! {S2, L2, R}
        };

        let builder_with_resources_generics = if sim_mode {
            quote! {'a, F, S, L, R2}
        } else {
            quote! {S, L, R2}
        };

        let builder_sim_callback_field_copy = if sim_mode {
            Some(quote! {
                sim_callback: self.sim_callback,
            })
        } else {
            None
        };

        let builder_with_log_path_method = if std {
            Some(quote! {
                #[allow(dead_code)]
                pub fn with_log_path(
                    self,
                    path: impl AsRef<std::path::Path>,
                    slab_size: Option<usize>,
                ) -> CuResult<#builder_name<#builder_log_path_generics>> {
                    Ok(self.with_unified_logger(::cu29::supervisor::open_log(path.as_ref(), slab_size)?))
                }
            })
        } else {
            None
        };

        let builder_with_unified_logger_method = if std {
            Some(quote! {
                #[allow(dead_code)]
                pub fn with_unified_logger(
                    self,
                    unified_logger: Arc<Mutex<UnifiedLoggerWrite>>,
                ) -> #builder_name<#builder_log_path_generics> {
                    self.with_logger::<MmapSectionStorage, UnifiedLoggerWrite>(unified_logger)
                }
            })
        } else {
            None
        };

        // backward compat on std non-parameterized impl.
        let std_application_impl = if sim_mode {
            // sim mode
            Some(quote! {
                        impl #application_name {
                            #[deprecated(
                                since = "1.2.0",
                                note = "use the typed lifecycle handle returned by `build()` instead"
                            )]
                            #[allow(deprecated)] // forwards to the deprecated raw trait method
                            pub fn start_all_tasks(&mut self, sim_callback: &mut impl FnMut(SimStep) -> SimOverride) -> CuResult<()> {
                                <Self as #app_trait<MmapSectionStorage, UnifiedLoggerWrite>>::start_all_tasks(self, sim_callback)
                            }
                            #[deprecated(
                                since = "1.2.0",
                                note = "use the typed lifecycle handle returned by `build()` instead"
                            )]
                            #[allow(deprecated)] // forwards to the deprecated raw trait method
                            pub fn run_one_iteration(&mut self, sim_callback: &mut impl FnMut(SimStep) -> SimOverride) -> CuResult<()> {
                                <Self as #app_trait<MmapSectionStorage, UnifiedLoggerWrite>>::run_one_iteration(self, sim_callback)
                            }
                            #[deprecated(
                                since = "1.2.0",
                                note = "use the typed lifecycle handle returned by `build()` instead"
                            )]
                            #[allow(deprecated)] // forwards to the deprecated raw trait method
                            pub fn run(&mut self, sim_callback: &mut impl FnMut(SimStep) -> SimOverride) -> CuResult<()> {
                                <Self as #app_trait<MmapSectionStorage, UnifiedLoggerWrite>>::run(self, sim_callback)
                            }
                            #[deprecated(
                                since = "1.2.0",
                                note = "use the typed lifecycle handle returned by `build()` instead"
                            )]
                            #[allow(deprecated)] // forwards to the deprecated raw trait method
                            pub fn stop_all_tasks(&mut self, sim_callback: &mut impl FnMut(SimStep) -> SimOverride) -> CuResult<()> {
                                <Self as #app_trait<MmapSectionStorage, UnifiedLoggerWrite>>::stop_all_tasks(self, sim_callback)
                            }
                            pub fn replay_recorded_copperlist(
                                &mut self,
                                clock_mock: &RobotClockMock,
                                copperlist: &CopperList<CuStampedDataSet>,
                                keyframe: Option<&KeyFrame>,
                            ) -> CuResult<()> {
                                <Self as CuRecordedReplayApplication<MmapSectionStorage, UnifiedLoggerWrite>>::replay_recorded_copperlist(
                                    self,
                                    clock_mock,
                                    copperlist,
                                    keyframe,
                                )
                            }
                        }
            })
        } else if std {
            // std and normal mode, we use the memory mapped starage for those
            Some(quote! {
                        impl #application_name {
                            #[deprecated(
                                since = "1.2.0",
                                note = "use the typed lifecycle handle returned by `build()` instead"
                            )]
                            #[allow(deprecated)] // forwards to the deprecated raw trait method
                            pub fn start_all_tasks(&mut self) -> CuResult<()> {
                                <Self as #app_trait<MmapSectionStorage, UnifiedLoggerWrite>>::start_all_tasks(self)
                            }
                            #[deprecated(
                                since = "1.2.0",
                                note = "use the typed lifecycle handle returned by `build()` instead"
                            )]
                            #[allow(deprecated)] // forwards to the deprecated raw trait method
                            pub fn run_one_iteration(&mut self) -> CuResult<()> {
                                <Self as #app_trait<MmapSectionStorage, UnifiedLoggerWrite>>::run_one_iteration(self)
                            }
                            #[deprecated(
                                since = "1.2.0",
                                note = "use the typed lifecycle handle returned by `build()` instead"
                            )]
                            #[allow(deprecated)] // forwards to the deprecated raw trait method
                            pub fn run(&mut self) -> CuResult<()> {
                                <Self as #app_trait<MmapSectionStorage, UnifiedLoggerWrite>>::run(self)
                            }
                            #[deprecated(
                                since = "1.2.0",
                                note = "use the typed lifecycle handle returned by `build()` instead"
                            )]
                            #[allow(deprecated)] // forwards to the deprecated raw trait method
                            pub fn stop_all_tasks(&mut self) -> CuResult<()> {
                                <Self as #app_trait<MmapSectionStorage, UnifiedLoggerWrite>>::stop_all_tasks(self)
                            }
                        }
            })
        } else {
            None // if no-std, let the user figure our the correct logger type they need to provide anyway.
        };

        let (builder_build_app_return, builder_build_app_wrap) = if sim_mode {
            (
                quote! { cu29::prelude::app::CuSimAppLifecycle<S, L, #application_name> },
                quote! { cu29::prelude::app::CuSimAppLifecycle },
            )
        } else {
            (
                quote! { cu29::prelude::app::CuAppLifecycle<S, L, #application_name> },
                quote! { cu29::prelude::app::CuAppLifecycle },
            )
        };

        let application_builder = Some(quote! {
            #builder_struct

            #builder_impl
            {
                #[allow(dead_code)]
                pub fn with_clock(mut self, clock: RobotClock) -> Self {
                    self.clock = Some(clock);
                    self
                }

                #[allow(dead_code)]
                pub fn with_logger<S2, L2>(
                    self,
                    unified_logger: Arc<Mutex<L2>>,
                ) -> #builder_name<#builder_with_logger_generics>
                where
                    S2: SectionStorage + 'static,
                    L2: UnifiedLogWrite<S2> + 'static,
                {
                    self.with_local_sink::<S2, L2, ::cu29::prelude::LogStream<S2, L2>>(unified_logger)
                }

                fn with_local_sink<S2: SectionStorage + 'static, L2: UnifiedLogWrite<S2> + 'static, Local2>(
                    self, unified_logger: Arc<Mutex<L2>>,
                ) -> #builder_name<#builder_with_logger_generics>
                where Local2: ::cu29::__private::LocalCopperListSink<S2, L2> + ::cu29::prelude::WriteStream<#mission_mod::CuList> + 'static,
                {
                    #builder_name {
                        clock: self.clock,
                        unified_logger,
                        instance_id: self.instance_id,
                        config_override: self.config_override,
                        save_effective_config: self.save_effective_config,
                        resources_factory: self.resources_factory,
                        #builder_sim_callback_field_copy
                        #builder_logstream_copy
                        #builder_clock_reference_copy
                        build_runtime: #application_name::build_with_resources::<S2, L2, Local2>,
                        _storage: core::marker::PhantomData,
                    }
                }

                #builder_with_unified_logger_method

                #[allow(dead_code)]
                pub fn with_instance_id(mut self, instance_id: u32) -> Self {
                    self.instance_id = instance_id;
                    self
                }

                pub fn with_resources<R2>(self, resources_factory: R2) -> #builder_name<#builder_with_resources_generics>
                where
                    R2: FnOnce(&#resource_config_ty) -> CuResult<ResourceManager>,
                {
                    #builder_name {
                        clock: self.clock,
                        unified_logger: self.unified_logger,
                        instance_id: self.instance_id,
                        config_override: self.config_override,
                        save_effective_config: self.save_effective_config,
                        resources_factory,
                        #builder_sim_callback_field_copy
                        #builder_logstream_copy
                        #builder_clock_reference_copy
                        build_runtime: self.build_runtime,
                        _storage: core::marker::PhantomData,
                    }
                }

                /// Save the effective configuration in log metadata (default: true).
                /// Static-config builds always omit it. When omitted, offline tools
                /// may need the runtime configuration supplied separately.
                pub fn save_effective_config(mut self, save: bool) -> Self {
                    self.save_effective_config = save;
                    self
                }

                #builder_with_config_method
                #builder_with_log_path_method
                #builder_sim_callback_method
                #builder_with_logstream_method
                #builder_with_clock_reference

                /// Builds the application wrapped in its compile-time checked
                /// lifecycle, in the `Initialized` state: start it with
                /// `start()` or drive the full cycle with `run_until_shutdown()`.
                /// The pre-typestate lifecycle methods remain callable on the
                /// returned handle (with deprecation warnings) until Copper 2.0.
                #[allow(dead_code)]
                #optimize_setup
                pub fn build(self) -> CuResult<#builder_build_app_return> {
                    Ok(#builder_build_app_wrap::new(self.build_impl()?))
                }

                #optimize_setup
                fn build_impl(self) -> CuResult<#application_name> {

                    let (config, config_source) = #builder_prepare_config_call;
                    let log_context = #application_name::prepare_log_metadata::<S, L>(
                        &self.unified_logger, &config, self.instance_id, self.save_effective_config,
                    )?;
                    #[allow(unused_mut)]
                    let mut resources = (self.resources_factory)(#resource_config_ref)?;
                    #builder_clock_setup
                    #builder_build_thread_pools_stmt
                    let app_resources = AppResources {
                        config,
                        config_source,
                        log_context: Some(log_context),
                        resources,
                        #builder_build_thread_pools_init
                        #clock_maintenance_init
                    };
                    (self.build_runtime)(
                        clock,
                        self.unified_logger,
                        app_resources,
                        self.instance_id,
                        #builder_logstream_arg
                        #builder_build_sim_callback_arg
                    )
                }
            }
        });

        let app_builder_inherent_impl = quote! {
            impl #application_name {
                #builder_ctor
            }
        };

        let sim_imports = if sim_mode {
            Some(quote! {
                use cu29::simulation::SimOverride;
                use cu29::simulation::CuTaskCallbackState;
                use cu29::simulation::CuSimSrcTask;
                use cu29::simulation::CuSimSrcTaskPack;
                use cu29::simulation::CuSimSinkTask;
                use cu29::simulation::CuSimBridge;
                use cu29::prelude::app::CuSimApplication;
                use cu29::prelude::app::CuRecordedReplayApplication;
                use cu29::cubridge::BridgeChannelSet;
            })
        } else {
            None
        };

        let sim_tasks = if sim_mode {
            Some(quote! {
                // This is the variation with stubs for the sources and sinks in simulation mode.
                // Not used if the used doesn't generate Sim.
                pub type CuSimTasks = #task_types_tuple_sim;
            })
        } else {
            None
        };

        let sim_inst_body = if task_sim_instances_init_code.is_empty() {
            quote! {
                let _ = (resources, thread_pools);
                Ok(())
            }
        } else {
            quote! { Ok(( #(#task_sim_instances_init_code),*, )) }
        };

        let sim_tasks_instanciator = if sim_mode {
            Some(quote! {
                pub fn tasks_instanciator_sim<'c>(
                    all_instances_configs: &[Option<&'c ComponentConfig>],
                    resources: &mut ResourceManager,
                    thread_pools: &[Option<Arc<ThreadPool>>],
                ) -> CuResult<CuSimTasks> {
                    #sim_inst_body
            }})
        } else {
            None
        };

        let tasks_inst_body_std = if task_instances_init_code.is_empty() {
            quote! {
                let _ = (resources, thread_pools);
                Ok(())
            }
        } else {
            quote! { Ok(( #(#task_instances_init_code),*, )) }
        };

        let tasks_inst_body_nostd = if task_instances_init_code.is_empty() {
            quote! {
                let _ = resources;
                Ok(())
            }
        } else {
            quote! { Ok(( #(#task_instances_init_code),*, )) }
        };

        let tasks_instanciator = if std {
            quote! {
                pub fn tasks_instanciator<'c>(
                    all_instances_configs: &[Option<&'c ComponentConfig>],
                    resources: &mut ResourceManager,
                    thread_pools: &[Option<Arc<ThreadPool>>],
                ) -> CuResult<CuTasks> {
                    #tasks_inst_body_std
                }
            }
        } else {
            // no thread pool in the no-std impl
            quote! {
                pub fn tasks_instanciator<'c>(
                    all_instances_configs: &[Option<&'c ComponentConfig>],
                    resources: &mut ResourceManager,
                ) -> CuResult<CuTasks> {
                    #tasks_inst_body_nostd
                }
            }
        };

        // Build the rayon thread pools declared under `runtime.thread_pools`,
        // indexed positionally to the config's pool order. Reserved pool ids
        // (such as `"rt"`, applied directly to parallel-rt stage workers) leave
        // a `None` slot so background-task pool indices stay aligned.
        // `threads: auto` is sized from this mission's own background tasks.
        let thread_pools_instanciator = if std {
            let mut background_tasks_per_pool = BTreeMap::<&str, usize>::new();
            for (pool_name, _) in task_specs
                .background_pools
                .iter()
                .zip(&task_specs.background_flags)
                .filter(|(_, background)| **background)
            {
                *background_tasks_per_pool.entry(pool_name).or_default() += 1;
            }
            let pool_names = background_tasks_per_pool.keys();
            let pool_task_counts = background_tasks_per_pool.values();
            quote! {
                pub fn thread_pools_instanciator(
                    config: &CuConfig,
                ) -> CuResult<Vec<Option<Arc<ThreadPool>>>> {
                    let Some(runtime) = config.runtime.as_ref() else {
                        return Ok(Vec::new());
                    };
                    let mut pools: Vec<Option<Arc<ThreadPool>>> =
                        Vec::with_capacity(runtime.thread_pools.len());
                    for pool_spec in &runtime.thread_pools {
                        if pool_spec.id == cu29::config::RT_POOL {
                            pools.push(None);
                            continue;
                        }
                        let background_tasks: usize = match pool_spec.id.as_str() {
                            #(#pool_names => #pool_task_counts,)*
                            _ => 0,
                        };
                        let pool = cu29::thread_pool::build_pool(
                            &pool_spec.resolve_auto_threads(background_tasks),
                        )?;
                        pools.push(Some(Arc::new(pool)));
                    }
                    Ok(pools)
                }
            }
        } else {
            quote! {}
        };

        let imports = if std {
            quote! {
                use cu29::rayon::ThreadPool;
                use cu29::cuasynctask::CuAsyncSrcTask;
                use cu29::cuasynctask::CuAsyncTask;
                use cu29::resource::{ResourceBindings, ResourceManager};
                use cu29::prelude::SectionStorage;
                use cu29::prelude::UnifiedLoggerWrite;
                use cu29::prelude::memmap::MmapSectionStorage;
                use cu29::__private::sync::{Arc, Mutex};
                use std::fmt::{Debug, Formatter};
                use std::fmt::Result as FmtResult;
                use std::mem::size_of;
                use std::boxed::Box;
            }
        } else {
            quote! {
                use alloc::boxed::Box;
                use alloc::string::String;
                use alloc::string::ToString;
                use cu29::__private::sync::{Arc, Mutex};
                use core::fmt::{Debug, Formatter};
                use core::fmt::Result as FmtResult;
                use core::mem::size_of;
                use cu29::prelude::SectionStorage;
                use cu29::resource::{ResourceBindings, ResourceManager};
            }
        };

        let task_mapping_defs = task_resource_mappings.defs.clone();
        let bridge_mapping_defs = bridge_resource_mappings.defs.clone();

        let supervised_start = (!sim_mode && all_missions.iter().any(|(id, _)| id != "default")).then(|| {
            let config = (std && !static_config).then(|| quote!(builder.config_override = settings.config.clone();));
            let reference = clock_sync_enabled.then(|| quote!(builder.clock_reference = settings.reference.as_mut().map(|open| open()).transpose()?;));
            let manual_telemetry = manual.then(||quote!{builder.logstream = settings.manual_telemetry.as_mut().map(|open|open()).transpose()?;});
            let telemetry = logstream_enabled.then(|| quote!(builder.logstream = settings.telemetry.as_mut().map(|open| open()).transpose()?;));
            quote! {
                pub(super) fn start_supervised<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static, Local: #local_sink_bound>(
                    settings: &mut ::cu29::supervisor::MissionSettings<'_>, logger: Arc<Mutex<L>>,
                    migrate: impl FnOnce(&mut #application_name) -> CuResult<()>
                ) -> CuResult<::cu29::app::CuAppLifecycle<S,L,#application_name,::cu29::app::Running>> {
                    let mut builder = #application_name::builder()
                        .with_local_sink::<S,L,Local>(logger)
                        .with_instance_id(settings.instance_id)
                        .save_effective_config(settings.save_effective_config);
                    builder.clock = settings.clock.clone();
                    #config
                    #reference
                    #telemetry
                    #manual_telemetry
                    let mut app = if let Some(resources) = settings.resources.as_mut() {
                        builder.with_resources(resources).build()?
                    } else {
                        builder.build()?
                    };
                    if settings.clock.is_none() {
                        settings.clock = Some(app.clock());
                    }
                    migrate(app.inner_mut())?;
                    ::cu29::app::start_managed(app)
                }
            }
        });
        // Convert the modified struct back into a TokenStream
        let mission_mod_tokens = quote! {
            mod #mission_mod {
                use super::*;  // import the modules the main app did.

                #mission_constant_contents

                use cu29::bincode::Encode;
                use cu29::bincode::enc::Encoder;
                use cu29::bincode::error::EncodeError;
                use cu29::bincode::Decode;
                use cu29::bincode::de::Decoder;
                use cu29::bincode::de::DecoderImpl;
                use cu29::bincode::error::DecodeError;
                use cu29::clock::RobotClock;
                use cu29::clock::RobotClockMock;
                use cu29::config::CuConfig;
                use cu29::config::ComponentConfig;
                use cu29::curuntime::CuRuntime;
                use cu29::curuntime::CuRuntimeBuilder;
                use cu29::curuntime::CuRuntimeParts;
                use cu29::curuntime::KeyFrame;
                use cu29::curuntime::RuntimeLifecycleConfigSource;
                use cu29::curuntime::RuntimeLifecycleEvent;
                use cu29::curuntime::RuntimeLifecycleRecord;
                use cu29::CuResult;
                use cu29::CuError;
                use cu29::cutask::CuSrcTask;
                use cu29::cutask::CuSinkTask;
                use cu29::cutask::CuTask;
                use cu29::cutask::CuStatelessTask;
                // Anytime tasks keep their raw type in the tuple; lifecycle
                // calls resolve through this trait import.
                #[allow(unused_imports)]
                use cu29::cutask_anytime::CuAnytimeTask;
                use cu29::cutask::CuMsg;
                use cu29::cutask::CuMsgMetadata;
                use cu29::copperlist::CopperList;
                use cu29::monitoring::CuMonitor; // Trait import.
                use cu29::monitoring::CuComponentState;
                use cu29::monitoring::Decision;
                use cu29::prelude::app::CuApplication;
                use cu29::prelude::debug;
                use cu29::prelude::stream_write;
                use cu29::prelude::UnifiedLogType;
                use cu29::prelude::UnifiedLogWrite;
                use cu29::prelude::WriteStream;

                #imports

                #sim_imports

                // Not used if a monitor is present
                #[allow(unused_imports)]
                use cu29::monitoring::NoMonitor;

                // This is the heart of everything.
                // CuTasks is the list of all the tasks types.
                // CuList is a CopperList with the list of all the messages types as msgs.
                pub type CuTasks = #task_types_tuple;
                pub type CuBridges = #bridges_type_tokens;
                #sim_bridge_channel_defs
                #resources_module
                #resources_instanciator_fn
                #static_task_configs
                #clock_reference_factory
                #task_mapping_defs
                #bridge_mapping_defs
                #(#autogenerated_output_warnings)*

                // One ZST per anytime node carrying its RON policy into the
                // type system; unset knobs const-fold away in AnytimeJob::check.
                #(#anytime_policy_defs)*

                #sim_tasks
                #sim_support
                #recorded_replay_support
                #sim_tasks_instanciator

                pub const TASK_IDS: &'static [&'static str] = &[#( #task_ids ),*];
                pub const MONITORED_COMPONENTS: &'static [cu29::monitoring::MonitorComponentMetadata] =
                    &[#( #monitored_component_entries ),*];
                pub const CULIST_COMPONENT_MAPPING: &'static [cu29::monitoring::ComponentId] =
                    &[#( cu29::monitoring::ComponentId::new(#culist_component_mapping) ),*];
                pub const MONITOR_LAYOUT: cu29::monitoring::CopperListLayout =
                    cu29::monitoring::CopperListLayout::new(
                        MONITORED_COMPONENTS,
                        CULIST_COMPONENT_MAPPING,
                    );
                #parallel_rt_metadata_defs

                #[inline]
                pub fn monitor_component_label(
                    component_id: cu29::monitoring::ComponentId,
                ) -> &'static str {
                    MONITORED_COMPONENTS[component_id.index()].id()
                }

                #culist_support
                #parallel_rt_support_tokens

                #tasks_instanciator
                #thread_pools_instanciator
                #bridges_instanciator

                pub fn monitor_instanciator(
                    config: &CuConfig,
                    metadata: ::cu29::monitoring::CuMonitoringMetadata,
                    runtime: ::cu29::monitoring::CuMonitoringRuntime,
                ) -> #monitor_type {
                    #monitor_instanciator_body
                }

                const __CU_STORAGE_COUNT: usize = #copperlist_count_tokens;

                // The application for this mission
                #app_resources_struct
                pub #application_struct

                #app_inherent_impl
                #app_drop_impl
                #app_builder_inherent_impl
                #app_metadata_impl
                #app_output_impl
                #app_reflect_impl
                #app_runtime_copperlist_impl
                #application_impl
                #live_replay_impl
                #recorded_replay_app_impl
                #distributed_replay_app_impl

                #std_application_impl

                #application_builder
                #supervised_start
            }

        };
        all_missions_tokens.push(mission_mod_tokens);
    }

    let default_application_tokens = if all_missions
        .iter()
        .any(|(mission_name, _)| mission_name == "default")
    {
        let default_builder = quote! {
            #[allow(unused_imports)]
            use default::#builder_name;
        };
        quote! {
            #default_builder

            #[allow(unused_imports)]
            use default::AppResources;

            #[allow(unused_imports)]
            use default::resources as app_resources;

            #[allow(unused_imports)]
            use default::#application_name;
        }
    } else {
        quote!() // do nothing
    };

    let mission_module_names = all_missions
        .iter()
        .map(|(mission, _)| {
            parse_str::<Ident>(mission)
                .expect("Could not make an identifier of the mission name")
                .unraw()
                .to_string()
        })
        .collect::<BTreeSet<_>>();
    let root_constant_modules = constant_modules.root_modules_except(&mission_module_names);

    let migrations = match missions::migrations(application_name, &transitions, &migration_slots, &live_ids, sim_mode) {
        Ok(tokens) => tokens,
        Err(error) => return return_error(error),
    };
    let mission_api = if !sim_mode && all_missions.iter().any(|(name, _)| name != "default") {
        let modules = all_missions.iter().map(|(name, _)| parse_str::<Ident>(name).unwrap()).collect::<Vec<_>>();
        missions::generate(application_name, &application_struct.vis, &modules, &transitions, &live_ids)
    } else {
        quote!()
    };

    let result: proc_macro2::TokenStream = quote! {
        #root_constant_modules
        #mission_api
        #migrations
        #(#all_missions_tokens)*
        #default_application_tokens
    };

    result.into()
}
