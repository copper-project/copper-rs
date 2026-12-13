use super::*;

pub(super) fn dataset_support(
    direct_deliveries: &BTreeMap<u32, u32>,
    plan: &CuExecutionLoop,
    packs: &[OutputPack],
    helpers: &[Option<Ident>],
    modes: &[HandleContent],
    count: usize,
    codecs: &[Option<SlotCodecBinding>],
) -> proc_macro2::TokenStream {
    let mut capture = vec![true; packs.len()];
    for unit in &plan.steps {
        let CuExecutionUnit::Step(step) = unit else {
            continue;
        };
        let slot = step.output_msg_pack.as_ref().unwrap().culist_index;
        if direct_deliveries.contains_key(&slot) {
            // A twin may start after the producing occurrence.
            continue;
        }
        let policy = step.node.streaming();
        if policy.replay != cu29_runtime::config::StreamReplay::Reconstruct {
            continue;
        }
        if step.task_type != CuTaskType::Regular
            || step.node.get_flavor() != Flavor::Task
            || step.node.is_background()
            || step.node.is_anytime()
            || !step.node.is_logging_enabled()
        {
            return quote! { compile_error!("reconstruct requires an ordinary, synchronous, logged deterministic task"); };
        }
        capture[slot as usize] = false;
    }
    let hybrid = capture.contains(&false);
    if hybrid
        && (cfg!(feature = "flat-copperlist-encoding")
            || codecs.iter().any(Option::is_some)
            || modes.iter().any(|mode| *mode != HandleContent::default()))
    {
        return quote! { compile_error!("hybrid streaming currently requires the lossless native compressed codec and full handle capture"); };
    }
    let encode = build_compressed_culist_tuple_encode(packs, helpers, modes, count, Some(&capture));
    let mut validate = Vec::new();
    let mut digests = Vec::new();
    let mut reconstruction = Vec::new();
    let mut metadata = Vec::new();
    for (i, pack) in packs.iter().enumerate() {
        let slot = syn::Index::from(i);
        for port in 0..pack.msg_types.len() {
            let access = if pack.is_multi() {
                let port = syn::Index::from(port);
                quote! { #slot.#port }
            } else {
                quote! { #slot }
            };
            if !capture[i] {
                validate.push(quote! {
                    if self.0.#access.payload().is_some() {
                        return Err(::cu29::logstream::Error::InvalidConfig("reconstructed payload must be omitted"));
                    }
                });
                digests.push(quote! { self.0.#access.payload().encode(encoder)?; });
            }
            reconstruction.push(!capture[i]);
            let destination = if pack.storage.is_some() {
                let port = syn::Index::from(port);
                let port = pack.is_multi().then(|| quote!(.#port));
                quote!(self.0.#slot.detach_for_replay() #port)
            } else {
                quote!(self.0.#access)
            };
            metadata.push(quote! {
                #destination.tov = captured.0.#access.tov;
                #destination.metadata = captured.0.#access.metadata.clone();
            });
        }
    }
    let selective_capture = hybrid && !reconstruction.is_empty();
    let schema = selective_capture
        .then(|| quote! { schema.reconstruction = Self::RECONSTRUCTION.to_vec(); });
    quote! {
        #encode
        impl ::cu29::logstream::capture::CaptureDataSet for CuStampedDataSet {
            const RECONSTRUCTION: &'static [bool] = &[#(#reconstruction),*];
            const SELECTIVE_CAPTURE: Option<bool> = Some(#selective_capture);
            fn stream_schema() -> ::cu29::logstream::ApplicationSchema {
                #[allow(unused_mut)]
                let mut schema = ::cu29::logstream::ApplicationSchema::from_output_specs(
                    <Self as MatchingTasks>::get_output_specs());
                #schema
                schema
            }
            fn encode_capture<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
                self.__encode_capture(encoder)
            }
            fn validate_capture(&self) -> ::cu29::logstream::Result<()> {
                #(#validate)*
                Ok(())
            }
            ::cu29::logstream::__with_reconstruction_verification! {
                fn encode_reconstruction<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
                    let _ = &encoder;
                    #(#digests)*
                    Ok(())
                }
            }
            fn restore_sender_metadata(&mut self, captured: &Self) { #(#metadata)* }
        }
    }
}

pub(super) fn runtime_support(
    direct_deliveries: &BTreeMap<u32, u32>,
    app: &Ident,
    mission: &Ident,
    mission_index: u32,
    plan: &CuExecutionLoop,
    entities: &[ExecutionEntity],
) -> proc_macro2::TokenStream {
    let mut reconstruct_arms = Vec::new();
    let mut lifecycle_arms = Vec::new();
    for unit in &plan.steps {
        let CuExecutionUnit::Step(step) = unit else {
            continue;
        };
        if !matches!(
            entities[step.node_id as usize].kind,
            ExecutionEntityKind::Task { .. }
        ) || step.node.streaming().replay != cu29_runtime::config::StreamReplay::Reconstruct
        {
            continue;
        }
        let slot = step.output_msg_pack.as_ref().unwrap().culist_index;
        if direct_deliveries.contains_key(&slot) {
            continue;
        }
        let variant = Ident::new(&config_id_to_enum(&step.node.get_id()), Span::call_site());
        let slot = syn::Index::from(slot as usize);
        let ports = step.output_msg_pack.as_ref().unwrap().msg_types.len();
        let metadata: Vec<_> = (0..ports).map(|port| {
            let (output, recorded) = if ports == 1 { (quote! { output }, quote! { captured.msgs.0.#slot }) }
            else { let port = syn::Index::from(port); (quote! { output.#port }, quote! { captured.msgs.0.#slot.#port }) };
            quote! { #output.tov = #recorded.tov; #output.metadata = #recorded.metadata.clone(); }
        }).collect();
        let recorded = if ports == 1 {
            quote! { captured.msgs.0.#slot }
        } else {
            quote! { captured.msgs.0.#slot.0 }
        };
        reconstruct_arms.push(quote! {
            #mission::SimStep::#variant(CuTaskCallbackState::Process(_, _)) => {
                if let Some(start) = Option::<CuTime>::from(#recorded.metadata.process_time.start) {
                    clock_mock.set_value(start.as_nanos());
                }
                SimOverride::ExecuteByRuntime
            }
            #mission::SimStep::#variant(CuTaskCallbackState::ProcessCompleted(output)) => {
                #(#metadata)*
                SimOverride::ExecutedBySim
            }
            #mission::SimStep::#variant(_) => SimOverride::ExecuteByRuntime,
        });
        lifecycle_arms
            .push(quote! { #mission::SimStep::#variant(_) => SimOverride::ExecuteByRuntime, });
    }
    let twin_builder = if cfg!(feature = "static-config") {
        quote! {let builder = Self::builder().with_clock(clock);}
    } else {
        quote! {                let mut config = CuConfig::deserialize_ron(&Self::original_config())?;
                        let logging = config.logging.get_or_insert_with(Default::default);
                        logging.enable_task_logging = false;
                        logging.enable_keyframe_logging = false;
                        let builder = Self::builder().with_clock(clock).with_config(config)
        ;}
    };
    quote! {
        impl #app {
            /// Start a live twin from this graph; Copper owns receive, archive and replay workers.
            pub fn twin<R: ::cu29::logstream::CuStreamRx + 'static>(rx: R)
                -> ::cu29::logstream::CuTwinBuilder<Self, ::cu29::logstream::FecTelemetryRx<R>> {
                ::cu29::logstream::CuTwin::<Self>::builder(rx)
            }
            /// Receive native records decoded by a customer protocol.
            pub fn from_telemetry<R: ::cu29::logstream::protocol::CuTelemetryRx + 'static>(rx: R)
                -> ::cu29::logstream::CuTwinBuilder<Self, R> {
                ::cu29::logstream::CuTwin::<Self>::from_telemetry(rx)
            }
        }
        impl ::cu29::logstream::twin::LiveReplay for #app {
            type DataSet = #mission::CuStampedDataSet;
            const MISSION_INDEX: u32 = #mission_index;
            fn seal_archive_metadata(logger: &mut cu29::prelude::UnifiedLoggerWrite, metadata: &cu29::prelude::ApplicationMetadata) -> CuResult<()> {
                Self::seal_log_metadata::<cu29::prelude::memmap::MmapSectionStorage, _>(logger, metadata)
            }
            #[allow(deprecated)]
            fn build_twin() -> CuResult<(Self, RobotClockMock)> {
                let (clock, mock) = RobotClock::mock();
                #twin_builder
                let mut app = builder
                    .with_sim_callback(&mut |_| SimOverride::ExecutedBySim).build()?.into_inner();
                <Self as CuSimApplication<NoopSectionStorage, NoopLogger>>::start_all_tasks(&mut app,
                    &mut |step| match step { #(#lifecycle_arms)* _ => SimOverride::ExecutedBySim })?;
                Ok((app, mock))
            }
            #[allow(deprecated)]
            fn stop_twin(&mut self) -> CuResult<()> {
                <Self as CuSimApplication<NoopSectionStorage, NoopLogger>>::stop_all_tasks(self,
                    &mut |step| match step { #(#lifecycle_arms)* _ => SimOverride::ExecutedBySim })
            }
            #[allow(deprecated)]
            fn replay_capture(&mut self, clock_mock: &RobotClockMock,
                captured: &mut CopperList<Self::DataSet>, keyframe: Option<&KeyFrame>) -> CuResult<()> {
                use ::cu29::logstream::capture::CaptureDataSet;
                cu29::continuity::validate_replay_continuity(
                    self.copper_runtime.copperlists_manager.next_cl_id(), captured.id,
                    keyframe.map(|frame| frame.culistid))?;
                let timestamp = keyframe.map(|frame| frame.timestamp)
                    .or_else(|| cu29::simulation::recorded_copperlist_timestamp(captured))
                    .ok_or_else(|| CuError::from("capture has no sender timestamp"))?;
                self.copper_runtime.copperlists_manager.prepare_recorded_replay(captured.id)?;
                if let Some(frame) = keyframe {
                    <Self as CuSimApplication<NoopSectionStorage, NoopLogger>>::restore_keyframe(self, frame)?;
                    self.copper_runtime.set_forced_keyframe_timestamp(timestamp);
                    self.copper_runtime.lock_keyframe(frame);
                }
                clock_mock.set_value(timestamp.as_nanos());
                let mut completed = false;
                let mut callback = |step: #mission::SimStep<'_>| -> SimOverride { match step {
                    #mission::SimStep::CopperListCompleted(list) => {
                        list.msgs.restore_sender_metadata(&captured.msgs);
                        core::mem::swap(&mut captured.msgs, &mut list.msgs);
                        completed = true;
                        SimOverride::ExecutedBySim
                    }
                    #(#reconstruct_arms)*
                    other => {
                        let result = #mission::recorded_replay_step(other, captured);
                        if result == SimOverride::ExecuteByRuntime { SimOverride::ExecutedBySim } else { result }
                    }
                }};
                <Self as CuSimApplication<NoopSectionStorage, NoopLogger>>::run_one_iteration(self, &mut callback)?;
                if !completed { return Err(CuError::from("live replay aborted before completing the CopperList")); }
                Ok(())
            }
        }
    }
}
