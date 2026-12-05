//! Runtime reflection helpers built on top of `bevy_reflect`.

#[cfg(feature = "reflect")]
use alloc::format;
use alloc::string::String;
#[cfg(feature = "reflect")]
use alloc::vec::Vec;

#[cfg(feature = "reflect")]
pub use bevy_reflect::*;
#[cfg(feature = "reflect")]
pub use bevy_reflect::{
    array::{Array, ArrayInfo},
    enums::{Enum, EnumInfo, VariantInfo, VariantType},
    list::{List, ListInfo},
    map::{Map, MapInfo},
    set::{Set, SetInfo},
    structs::{Struct, StructInfo},
    tuple::{Tuple, TupleInfo},
    tuple_struct::{TupleStruct, TupleStructInfo},
};

#[cfg(feature = "reflect")]
pub trait ReflectTypePath: TypePath {}

#[cfg(feature = "reflect")]
impl<T: TypePath> ReflectTypePath for T {}

// Cargo cannot condition dependencies on a disabled feature.
#[cfg(feature = "reflect")]
use cu29_reflect_derive as _;
#[cfg(not(feature = "reflect"))]
pub use cu29_reflect_derive::Reflect;

#[cfg(not(feature = "reflect"))]
pub trait Reflect: 'static {}

#[cfg(not(feature = "reflect"))]
impl<T: 'static> Reflect for T {}

#[cfg(not(feature = "reflect"))]
pub trait TypePath {
    fn type_path() -> &'static str {
        core::any::type_name::<Self>()
    }

    fn short_type_path() -> &'static str {
        core::any::type_name::<Self>()
    }

    fn type_ident() -> Option<&'static str> {
        None
    }

    fn crate_name() -> Option<&'static str> {
        None
    }

    fn module_path() -> Option<&'static str> {
        None
    }
}

/// Returns the canonical payload type path used by generated output metadata.
#[doc(hidden)]
#[inline]
#[cfg(feature = "reflect")]
pub fn __payload_type_path<T: TypePath>() -> &'static str {
    T::type_path()
}

/// Returns the canonical payload type path used by generated output metadata.
#[doc(hidden)]
#[inline]
#[cfg(not(feature = "reflect"))]
pub fn __payload_type_path<T>() -> &'static str {
    core::any::type_name::<T>()
}

#[cfg(not(feature = "reflect"))]
macro_rules! impl_type_path_for_primitives {
    ($($ty:ty),* $(,)?) => {
        $(impl TypePath for $ty {})*
    };
}

#[cfg(not(feature = "reflect"))]
impl_type_path_for_primitives!(
    (),
    bool,
    char,
    str,
    u8,
    u16,
    u32,
    u64,
    u128,
    usize,
    i8,
    i16,
    i32,
    i64,
    i128,
    isize,
    f32,
    f64,
);

#[cfg(not(feature = "reflect"))]
pub trait ReflectTypePath {}

#[cfg(not(feature = "reflect"))]
impl<T> ReflectTypePath for T {}

#[cfg(not(feature = "reflect"))]
pub trait GetTypeRegistration {}

#[cfg(not(feature = "reflect"))]
impl<T> GetTypeRegistration for T {}

#[cfg(not(feature = "reflect"))]
#[derive(Debug, Default, Clone, Copy)]
pub struct TypeInfo;

#[cfg(not(feature = "reflect"))]
#[derive(Debug, Default)]
pub struct TypeRegistry;

#[cfg(not(feature = "reflect"))]
impl TypeRegistry {
    pub fn register<T>(&mut self) {
        let _ = core::any::type_name::<T>();
    }
}

/// Runtime task-reflect contract exposed by generated Copper applications.
pub trait ReflectTaskIntrospection {
    /// Returns a reflected immutable task instance for the given task id.
    fn reflect_task(&self, task_id: &str) -> Option<&dyn Reflect>;

    /// Returns a reflected mutable task instance for the given task id.
    fn reflect_task_mut(&mut self, task_id: &str) -> Option<&mut dyn Reflect>;

    /// Registers reflected schema types for this mission's app (tasks, messages, bridges).
    fn register_reflect_types(_registry: &mut TypeRegistry) {}

    /// Returns the reflected type path used as the task's debug-state schema.
    fn debug_state_type_path(_task_id: &str) -> Option<&'static str> {
        None
    }

    /// Borrows the task's current debug-state view.
    fn with_debug_state<R>(&self, _task_id: &str, _f: impl FnOnce(&dyn Reflect) -> R) -> Option<R> {
        None
    }
}

/// Dumps a stable, human-readable schema snapshot for the registered reflected types.
///
/// This is intended for diagnostics, examples, and contract validation.
#[cfg(feature = "reflect")]
pub fn dump_type_registry_schema(registry: &TypeRegistry) -> String {
    let mut entries: Vec<(&'static str, String)> = registry
        .iter()
        .map(|registration| {
            let info = registration.type_info();
            (info.type_path(), format!("{info:#?}"))
        })
        .collect();

    entries.sort_by_key(|(left, _)| *left);

    let mut dump = String::new();
    for (type_path, info_dump) in entries {
        dump.push_str("=== ");
        dump.push_str(type_path);
        dump.push_str(" ===\n");
        dump.push_str(&info_dump);
        dump.push('\n');
    }
    dump
}

#[cfg(not(feature = "reflect"))]
pub fn dump_type_registry_schema(_registry: &TypeRegistry) -> String {
    String::new()
}

#[cfg(all(test, not(feature = "reflect")))]
mod tests {
    use super::{__payload_type_path, TypePath};

    struct PayloadWithoutTypePath;

    fn assert_type_path<T: TypePath + ?Sized>() {}

    #[test]
    fn unit_and_primitive_type_paths_exist_without_reflect() {
        assert_type_path::<()>();
        assert_type_path::<i8>();
    }

    #[test]
    fn payload_type_path_does_not_require_type_path_without_reflect() {
        assert_eq!(
            __payload_type_path::<PayloadWithoutTypePath>(),
            core::any::type_name::<PayloadWithoutTypePath>()
        );
    }
}
