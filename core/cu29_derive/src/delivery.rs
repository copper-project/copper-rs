//! Physical record fields for resolved connections with distinct horizons.
use super::*;

#[derive(Clone, Copy)]
pub(super) struct SharedDelivery {
    pub source: u32,
    pub port: usize,
    pub offset: u32,
    pub field: u32,
}

pub(super) fn resolve_storage(
    plan: &mut CuExecutionLoop,
    fields: u32,
) -> (BTreeMap<u32, u32>, Vec<SharedDelivery>) {
    let mut offsets = BTreeMap::<u32, BTreeSet<(usize, u32)>>::new();
    for unit in &plan.steps {
        let CuExecutionUnit::Step(step) = unit else {
            continue;
        };
        for input in &step.input_msg_indices_types {
            let offset = match input.delivery {
                cu29_runtime::config::ConnectionDelivery::Plus(d) => d,
                cu29_runtime::config::ConnectionDelivery::Current => 0,
                _ => unreachable!("plan contains an unresolved connection"),
            };
            offsets
                .entry(input.culist_index)
                .or_default()
                .insert((input.src_port, offset));
        }
    }
    let mut direct = BTreeMap::new();
    let mut shared = Vec::new();
    for (source, ports) in offsets {
        let first = ports.first().unwrap().1;
        if ports.iter().all(|(_, offset)| *offset == first) {
            if first > 0 {
                direct.insert(source, first);
            }
        } else {
            for (port, offset) in ports.into_iter().filter(|(_, offset)| *offset > 0) {
                shared.push(SharedDelivery {
                    source,
                    port,
                    offset,
                    field: fields + shared.len() as u32,
                });
            }
        }
    }
    for unit in &mut plan.steps {
        let CuExecutionUnit::Step(step) = unit else {
            continue;
        };
        for input in &mut step.input_msg_indices_types {
            if let Some(route) = shared.iter().find(|r| {
                r.source == input.culist_index
                    && r.port == input.src_port
                    && input.delivery == cu29_runtime::config::ConnectionDelivery::Plus(r.offset)
            }) {
                input.culist_index = route.field;
                input.src_port = 0;
            }
        }
    }
    (direct, shared)
}

pub(super) fn add_arrival_packs(
    packs: &mut Vec<OutputPack>,
    routes: &[SharedDelivery],
) -> proc_macro2::TokenStream {
    let mut projections = Vec::new();
    for route in routes {
        let pack = &packs[route.source as usize];
        let publication = pack.slot_type();
        let ty = &pack.msg_types[route.port];
        let msg_name = pack.msg_type_names[route.port].clone();
        let marker = format_ident!("__CuArrival{}", route.field);
        let port = syn::Index::from(route.port);
        let project = if pack.is_multi() {
            quote!(&pack.#port)
        } else {
            quote!(pack)
        };
        projections.push(quote! {
            #[doc(hidden)]
            pub struct #marker;
            impl cu29::copperlist::publication::Project<#publication,CuMsg<#ty>> for #marker {
                #[inline(always)]
                fn get(pack: &#publication) -> &CuMsg<#ty> { #project }
            }
        });
        let arrival = OutputPack {
            msg_types: vec![ty.clone()],
            msg_type_names: vec![msg_name],
            storage: Some(
                parse_quote!(cu29::copperlist::publication::Arrival<#publication, CuMsg<#ty>, #marker>),
            ),
            omit_payload: false,
        };
        packs[route.source as usize].storage =
            Some(parse_quote!(cu29::copperlist::publication::Publication<#publication>));
        debug_assert_eq!(packs.len(), route.field as usize);
        packs.push(arrival);
    }
    quote!(#(#projections)*)
}

pub(super) fn bind_shared(
    step: &CuExecutionStep,
    schedule: &ExecutionSchedule,
    body: proc_macro2::TokenStream,
    worker: bool,
) -> proc_macro2::TokenStream {
    let pack = step.output_msg_pack.as_ref().unwrap();
    let source = int2sliceindex(pack.culist_index);
    let routes = schedule
        .shared
        .iter()
        .filter(|route| route.source == pack.culist_index);
    let publishes = routes.map(|route| {
        let target = int2sliceindex(route.field);
        let offset = route.offset as usize;
        quote! {
            __cu_output!(future #offset, #target, |arrival: &mut _| __cu_publication!(#source).deliver(arrival))
                .ok_or_else(|| CuError::from("Missing reserved CopperList for shared publication"))?;
        }
    });
    let body = if !worker && step.phase != CuStepPhase::Whole {
        wrap_process_step_tokens(true, body)
    } else {
        body
    };
    let job = anytime_job_ident(&step.node.get_id());
    let was_live = (!worker && step.phase == CuStepPhase::AnytimeRefine)
        .then(|| quote!(let was_live = #job.is_some();));
    let finished = if worker || step.phase == CuStepPhase::Whole {
        quote!(true)
    } else if step.phase == CuStepPhase::AnytimeBase {
        quote!(#job.is_none())
    } else {
        quote!(was_live && #job.is_none())
    };
    let publish = quote! {{
        #was_live
        let outcome = #body;
        if matches!(outcome, Ok(cu29::curuntime::ProcessStepOutcome::Continue)) && #finished { #(#publishes)* }
        outcome
    }};
    if worker {
        publish
    } else {
        quote! {
            if (#publish)? == cu29::curuntime::ProcessStepOutcome::AbortCopperList {
                __cu_abort_copperlist = true;
                break '__cu_process_steps;
            }
        }
    }
}

/// Generated literals select these projections at compile time. Worker code
/// borrows only the individual cache-isolated field authorized for this step.
pub(super) fn access_arms(
    routes: &[SharedDelivery],
    worker: bool,
) -> (proc_macro2::TokenStream, proc_macro2::TokenStream) {
    let sources: BTreeSet<_> = routes.iter().map(|r| r.source).collect();
    let reads = sources
        .iter()
        .copied()
        .chain(routes.iter().map(|r| r.field))
        .map(|i| {
            let field = int2sliceindex(i);
            let read = if worker {
                quote!(unsafe { &*(*msgs).#field.value })
            } else {
                quote!(&*msgs.#field)
            };
            quote!((#field) => { #read };)
        });
    let writes = sources.iter().map(|&i| {
        let field = int2sliceindex(i);
        let write = if worker {
            quote!(unsafe { &mut *(*msgs).#field.value })
        } else {
            quote!(&mut *msgs.#field)
        };
        quote!((#field) => { #write };)
    });
    (quote!(#(#reads)*), quote!(#(#writes)*))
}
