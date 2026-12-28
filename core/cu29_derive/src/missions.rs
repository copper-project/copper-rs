//! Typed mission selection for live multi-mission applications.
use cu29_runtime::config::MissionTransition;
use proc_macro2::TokenStream;
use quote::{format_ident, quote};
use std::collections::{BTreeMap, BTreeSet};
use syn::{Ident, Visibility};

// Resolve tuple slots from the actual generated layouts, including filtered
// bridge channels and pipeline component regions. Sim and live use the same calls.
pub(crate) fn migrations(
    app: &Ident,
    transitions: &[MissionTransition],
    slots: &BTreeMap<(String, String), TokenStream>,
) -> Result<TokenStream, String> {
    let mut methods = TokenStream::new();
    for transition in transitions {
        let from = format_ident!("{}", transition.from);
        let to = format_ident!("{}", transition.to);
        let method = format_ident!("migrate_from_{}", from);
        let mut calls = Vec::new();
        for migration in &transition.migrate {
            let (src, dst, with) = migration.endpoints();
            let slot = |mission: &str, id: &str| {
                slots
                    .get(&(mission.to_owned(), id.to_owned()))
                    .ok_or_else(|| {
                        format!("Mission '{mission}' has no active component '{id}' to migrate")
                    })
            };
            let old = slot(&transition.from, src)?;
            let new = slot(&transition.to, dst)?;
            let call = match with {
                Some(path) => {
                    let path = syn::parse_str::<syn::Path>(path)
                        .map_err(|_| format!("Invalid migration function '{path}'"))?;
                    quote!(#path)
                }
                None => quote!(::cu29::cutask::Freezable::migrate),
            };
            calls.push(quote! { #call(&mut previous.#old, &mut next.#new)?; });
        }
        methods.extend(quote! {
            impl #to::#app {
                /// Apply the configured transfers from a stopped mission before starting this one.
                pub fn #method(&mut self, old: &mut #from::#app) -> ::cu29::CuResult<()> {
                    let previous = old.copper_runtime_mut();
                    let next = self.copper_runtime_mut();
                    #(#calls)*
                    Ok(())
                }
            }
        });
    }
    Ok(methods)
}

pub(crate) fn generate(
    app: &Ident,
    vis: &Visibility,
    modules: &[Ident],
    transitions: &[MissionTransition],
) -> TokenStream {
    let mission = format_ident!("{app}Mission");
    let active = format_ident!("{app}RunningMission");
    let names: Vec<_> = modules.iter().map(ToString::to_string).collect();
    let mut used = BTreeSet::new();
    let variants: Option<Vec<_>> = names
        .iter()
        .map(|n| {
            let variant = crate::utils::config_id_to_enum(n);
            if !used.insert(variant.clone()) {
                return None;
            }
            syn::parse_str::<Ident>(&variant).ok()
        })
        .collect();
    let variants = variants.as_deref().unwrap_or(modules);
    let api = quote!(::cu29::app);
    let pre = quote!(::cu29::prelude);
    let result = quote!(::cu29::CuResult);
    let runner = format_ident!("{app}Runner");
    let activate = |local: TokenStream| {
        let arms = transitions.iter().map(|transition| {
            let index = |id:&str| names.iter().position(|n|n==id).expect("validated mission");
            let source = &variants[index(&transition.from)];
            let dest = &variants[index(&transition.to)];
            let module = &modules[index(&transition.to)];
            let method = format_ident!("migrate_from_{}",transition.from);
            quote! {
                (Some(#active::#source(old)), Self::#dest) => {
                    let mut stopped = old.stop().map_err(|failure|failure.error)?;
                    let running = #module::start_supervised::<_,_,#local>(settings, logger, move |next| {
                        next.#method(stopped.stopped_mut())
                    })?;
                    Ok(#active::#dest(running))
                }
            }
        });
        quote! {
            match (previous,self) {
                #(#arms)*
                (old,target) => {
                    if let Some(old) = old { #api::ActiveMission::stop(old)?; }
                    match target { #(Self::#variants => Ok(#active::#variants(#modules::start_supervised::<_,_,#local>(settings,logger, |_| Ok(()))?))),* }
                }
            }
        }
    };
    let logged = activate(quote!(#pre::LogStream<S,L>));
    let default = activate(quote!(::cu29::curuntime::NullWriteStream));
    quote! {
        /// Runs the missions declared by this app.
        #vis type #runner<'a, S = #pre::NoopSectionStorage, L = #pre::NoopLogger> =
            ::cu29::supervisor::Supervisor<'a, #mission, S, L>;
        #[allow(non_camel_case_types)]
        #[derive(Clone, Copy, Debug, Eq, PartialEq)]
        #vis enum #mission { #(#variants),* }

        #[allow(non_camel_case_types)]
        #[doc(hidden)]
        #vis enum #active<S, L> {
            #(#variants(#api::CuAppLifecycle<S, L, #modules::#app, #api::Running>)),*
        }
        impl<S: #pre::SectionStorage + 'static, L: #pre::UnifiedLogWrite<S> + 'static> #api::ActiveMission for #active<S,L> {
            fn run_until(&mut self, requested: impl FnMut() -> bool) -> #result<#api::CuRunExit> {
                match self { #(Self::#variants(app) => app.run_until(requested)),* }
            }
            fn wait_until_ready(&mut self, timeout: #pre::CuDuration, ready: impl FnMut() -> bool) -> ::core::result::Result<(), #api::CuWaitError> {
                match self { #(Self::#variants(app) => app.wait_until_ready(timeout, ready)),* }
            }
            fn drain_until(&mut self, timeout: #pre::CuDuration, drained: impl FnMut() -> bool) -> ::core::result::Result<(), #api::CuWaitError> {
                match self { #(Self::#variants(app) => app.drain_until(timeout, drained)),* }
            }
            fn stop(self) -> #result<()> {
                match self { #(Self::#variants(app) => app.stop().map(drop).map_err(|failed| failed.error)),* }
            }
        }
        impl ::cu29::supervisor::ConfiguredMission for #mission {
            type Active<S: #pre::SectionStorage + 'static, L: #pre::UnifiedLogWrite<S> + 'static> = #active<S,L>;
            fn activate<S: #pre::SectionStorage + 'static, L: #pre::UnifiedLogWrite<S> + 'static>(
                self, previous: Option<Self::Active<S,L>>, settings: &mut ::cu29::supervisor::MissionSettings<'_>,
                logger: ::cu29::__private::sync::Arc<::cu29::__private::sync::Mutex<L>>
            ) -> #result<Self::Active<S,L>> {
                #logged
            }
            fn activate_default(
                self, previous: Option<Self::Active<#pre::NoopSectionStorage,#pre::NoopLogger>>, settings: &mut ::cu29::supervisor::MissionSettings<'_>,
                logger: ::cu29::__private::sync::Arc<::cu29::__private::sync::Mutex<#pre::NoopLogger>>
            ) -> #result<Self::Active<#pre::NoopSectionStorage, #pre::NoopLogger>> {
                #default
            }

        }
    }
}
