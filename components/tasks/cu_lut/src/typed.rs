//! Physical coordinates and channels backed by a borrowed, coherent image.

use crate::{Channels, Float, Image, Linear, Nearest, Policy, Spacing};
use core::marker::PhantomData;
use cu29::units::Quantity;

/// Coherent storage for a fixed set of quantities in logical order.
pub trait Row<S, const N: usize>: Sized {
    #[doc(hidden)]
    const IDS: [[u32; 2]; N];
    #[cfg(feature = "rerun")]
    #[doc(hidden)]
    const SYMBOLS: [[&'static str; 2]; N] = [["", ""]; N];
    /// Convert a record at an external format boundary.
    fn from_coherent(values: [S; N]) -> Self;
    /// Export a record in coherent units.
    fn coherent(&self) -> [S; N] {
        core::array::from_fn(|i| self.read(i))
    }
    #[doc(hidden)]
    fn read(&self, i: usize) -> S;
    #[doc(hidden)]
    fn visit(&mut self, visit: impl FnMut(usize, &mut S));
}

/// Typed spacing for each coordinate of an input row.
pub trait Axes<'a, S, const D: usize>: Row<S, D> {
    type Spacings;
    #[doc(hidden)]
    fn axes(spacings: Self::Spacings) -> [Spacing<'a, S>; D];
}

fn spacing<U: Quantity>(axis: Spacing<'_, U>) -> Spacing<'_, U::Scalar> {
    match axis {
        Spacing::Uniform { min, max, count } => {
            crate::uniform(min.coherent(), max.coherent(), count)
        }
        Spacing::Knots(k) => crate::knots(U::coherent_slice(k)),
    }
}

impl<'a, S, U: Quantity<Scalar = S>, const N: usize> Axes<'a, S, N> for [U; N] {
    type Spacings = [Spacing<'a, U>; N];
    fn axes(spacings: Self::Spacings) -> [Spacing<'a, S>; N] {
        spacings.map(spacing)
    }
}

/// Quantity selected by a logical index.
pub trait Column<const INDEX: usize> {
    type Unit: Quantity;
}

impl<U: Quantity, const N: usize, const INDEX: usize> Column<INDEX> for [U; N] {
    type Unit = U;
}

impl<S, U: Quantity<Scalar = S>, const N: usize> Row<S, N> for [U; N] {
    const IDS: [[u32; 2]; N] = [U::IDS; N];
    #[cfg(feature = "rerun")]
    const SYMBOLS: [[&'static str; 2]; N] = [U::SYMBOLS; N];
    fn from_coherent(values: [S; N]) -> Self {
        values.map(U::from_coherent)
    }
    #[inline(always)]
    fn read(&self, i: usize) -> S {
        self[i].coherent()
    }
    #[inline(always)]
    fn visit(&mut self, mut visit: impl FnMut(usize, &mut S)) {
        for (i, x) in self.iter_mut().enumerate() {
            visit(i, x.coherent_mut());
        }
    }
}

macro_rules! columns {
    (($($all:ident),+),$name:ident:$index:tt $(,$next:ident:$n:tt)*)=>{
        impl<$($all:Quantity),+> Column<$index> for ($($all,)+) {
            type Unit=$name;
        }
        columns!(($($all),+) $(,$next:$n)*);
    };
    (($($all:ident),+))=>{};
}

macro_rules! tuple {
    ($len:literal,$($name:ident:$index:tt),+) => {
        columns!(($($name),+),$($name:$index),+);
        impl<'a,S:Copy,$($name:Quantity<Scalar=S>),+> Axes<'a,S,$len> for ($($name,)+) {
            type Spacings=($(Spacing<'a,$name>,)+);
            fn axes(spacings:Self::Spacings)->[Spacing<'a,S>;$len]{[$(spacing(spacings.$index)),+]}
        }
        impl<S:Copy,$($name:Quantity<Scalar=S>),+> Row<S,$len> for ($($name,)+) {
            const IDS:[[u32;2];$len]=[$($name::IDS),+];
            #[cfg(feature = "rerun")]
            const SYMBOLS: [[&'static str; 2]; $len] = [$($name::SYMBOLS),+];
            fn from_coherent(values:[S;$len])->Self { ($($name::from_coherent(values[$index]),)+) }
            #[inline(always)]
            fn read(&self,i:usize)->S { match i { $($index=>self.$index.coherent(),)+ _=>unreachable!() } }
            #[inline(always)]
            fn visit(&mut self,mut visit:impl FnMut(usize,&mut S)) {
                $(visit($index,self.$index.coherent_mut());)+
            }
        }
    }
}
tuple!(1,A:0);
tuple!(2,A:0,B:1);
tuple!(3,A:0,B:1,C:2);
tuple!(4,A:0,B:1,C:2,D:3);
tuple!(5,A:0,B:1,C:2,D:3,E:4);
tuple!(6,A:0,B:1,C:2,D:3,E:4,F:5);
tuple!(7,A:0,B:1,C:2,D:3,E:4,F:5,G:6);
tuple!(8,A:0,B:1,C:2,D:3,E:4,F:5,G:6,H:7);
tuple!(9,A:0,B:1,C:2,D:3,E:4,F:5,G:6,H:7,I:8);
tuple!(10,A:0,B:1,C:2,D:3,E:4,F:5,G:6,H:7,I:8,J:9);
tuple!(11,A:0,B:1,C:2,D:3,E:4,F:5,G:6,H:7,I:8,J:9,K:10);
tuple!(12,A:0,B:1,C:2,D:3,E:4,F:5,G:6,H:7,I:8,J:9,K:10,L:11);
tuple!(13,A:0,B:1,C:2,D:3,E:4,F:5,G:6,H:7,I:8,J:9,K:10,L:11,M:12);
tuple!(14,A:0,B:1,C:2,D:3,E:4,F:5,G:6,H:7,I:8,J:9,K:10,L:11,M:12,N:13);
tuple!(15,A:0,B:1,C:2,D:3,E:4,F:5,G:6,H:7,I:8,J:9,K:10,L:11,M:12,N:13,O:14);
tuple!(16,A:0,B:1,C:2,D:3,E:4,F:5,G:6,H:7,I:8,J:9,K:10,L:11,M:12,N:13,O:14,P:15);

pub(crate) struct Output<'a, R>(pub(crate) &'a mut R);
impl<S, R: Row<S, C>, const C: usize> Channels<S, C> for Output<'_, R> {
    #[inline(always)]
    fn each(&mut self, visit: impl FnMut(usize, &mut S)) {
        self.0.visit(visit);
    }
}

/// A one-axis section of a physical table.
pub type Line<'a, U, O, const C: usize, Q = f32, T = Q> = Table<'a, [U; 1], O, 1, C, Q, T>;

/// A table with a checked physical quantity per axis and channel.
/// The scalar widths default to f32. Queries borrow input and write in place.
///
/// ```compile_fail
/// use cu29::units::si::f32::{Angle, Force, Mass};
/// use cu_lut::Table;
/// fn query(map: &Table<'_, [Force; 1], [Angle; 1], 1, 1>, mass: Mass) {
///     map.sample(&[mass], &mut [Angle::default()]);
/// }
/// ```
pub struct Table<'a, I, O, const D: usize, const C: usize, Q = f32, T = Q> {
    pub(crate) image: Image<'a, Q, T, D, C>,
    schema: PhantomData<fn(I) -> O>,
}

#[cfg(feature = "std")]
const MAGIC: &[u8; 6] = b"CULUT\x03";

// A v3 envelope stores ordered (numerator, denominator) IDs around a scalar image.
// Strip it once so the target's query loop has exactly the original image layout.
const fn check_ids<const N: usize>(mut bytes: &[u8], ids: [[u32; 2]; N]) -> Option<&[u8]> {
    let mut i = 0;
    while i < N {
        let Some((pair, rest)) = bytes.split_first_chunk::<8>() else {
            return None;
        };
        let [a, b, c, d, e, f, g, h] = *pair;
        if u32::from_le_bytes([a, b, c, d]) != ids[i][0]
            || u32::from_le_bytes([e, f, g, h]) != ids[i][1]
        {
            return None;
        }
        bytes = rest;
        i += 1;
    }
    Some(bytes)
}

macro_rules! reader {
    ($q:ty) => {
        impl<'a, I: Row<$q, D>, O: Row<T, C>, const D: usize, const C: usize, T: Float>
            Table<'a, I, O, D, C, $q, T>
        {
            /// Check both quantity lists and validate the borrowed image once.
            pub const fn from_bytes(bytes: &'a [u8]) -> Result<Self, &'static str> {
                let [b'C', b'U', b'L', b'U', b'T', 3, d, c, body @ ..] = bytes else {
                    return Err("Expected a quantity-encoded LUT");
                };
                if *d as usize != D || *c as usize != C {
                    return Err("Wrong LUT shape");
                }
                let Some(body) = check_ids(body, I::IDS) else {
                    return Err("Wrong LUT input quantities");
                };
                let Some(body) = check_ids(body, O::IDS) else {
                    return Err("Wrong LUT output quantities");
                };
                match Image::<$q, T, D, C>::from_bytes(body) {
                    Ok(image) => Ok(Self {
                        image,
                        schema: PhantomData,
                    }),
                    Err(e) => Err(e),
                }
            }
        }
    };
}
reader!(f32);
reader!(f64);

impl<'a, I: Row<Q, D>, O: Row<T, C>, const D: usize, const C: usize, Q: Float, T: Float>
    Table<'a, I, O, D, C, Q, T>
{
    /// Generate a coherent uniform grid on the host.
    #[cfg(feature = "std")]
    pub fn encode(
        min: I,
        max: I,
        counts: [u32; D],
        measure: impl FnMut(I) -> O,
    ) -> Result<Vec<u8>, &'static str> {
        let grid = crate::Grid::new(core::array::from_fn(|i| {
            crate::uniform(min.read(i), max.read(i), counts[i])
        }))?;
        Self::encode_grid(&grid, crate::Layout::default(), measure)
    }

    #[cfg(feature = "std")]
    fn encode_grid(
        grid: &crate::Grid<'_, Q, D>,
        layout: crate::Layout<D>,
        mut measure: impl FnMut(I) -> O,
    ) -> Result<Vec<u8>, &'static str> {
        let image = grid.encode_with(layout, |p| measure(I::from_coherent(p)).coherent())?;
        let mut bytes = Vec::with_capacity(8 + 8 * (D + C) + image.len());
        bytes.extend(MAGIC);
        bytes.extend([D as u8, C as u8]);
        for pair in I::IDS.into_iter().chain(O::IDS) {
            for id in pair {
                bytes.extend(id.to_le_bytes());
            }
        }
        bytes.extend(image);
        Ok(bytes)
    }

    /// Return both endpoints and the number of nodes on axis A.
    pub fn axis<const A: usize>(&self) -> (I::Unit, I::Unit, u32)
    where
        I: Column<A>,
        I::Unit: Quantity<Scalar = Q>,
    {
        const {
            assert!(A < D);
        }
        let (min, max, n) = self.image.bounds(A);
        (I::Unit::from_coherent(min), I::Unit::from_coherent(max), n)
    }

    /// Borrow one typed channel without copying samples.
    pub fn channel<const K: usize>(&self) -> Table<'a, I, [O::Unit; 1], D, 1, Q, T>
    where
        O: Column<K>,
        O::Unit: Quantity<Scalar = T>,
    {
        Table {
            image: self.image.channel::<K>(),
            schema: PhantomData,
        }
    }

    /// Keep one typed input and fix all other coordinates by index.
    pub fn line<const A: usize>(
        &self,
        fixed: impl AsRef<[u32]>,
    ) -> Result<Line<'a, I::Unit, O, C, Q, T>, &'static str>
    where
        I: Column<A>,
        I::Unit: Quantity<Scalar = Q>,
    {
        Ok(Table {
            image: self.image.line::<A>(fixed)?,
            schema: PhantomData,
        })
    }

    /// Read a node by integer index.
    pub fn at(&self, index: &[u32; D], out: &mut O) -> bool {
        self.image.at_into(index, &mut Output(out))
    }
    /// Use a statically selected policy. A miss leaves output untouched.
    #[inline(always)]
    pub fn interpolate<M: Policy<Q, T, D>>(&self, point: &I, out: &mut O) -> bool {
        self.image
            .interpolate_into::<M>(|i| point.read(i), &mut Output(out))
    }
    /// Read the nearest node.
    #[inline]
    pub fn nearest(&self, point: &I, out: &mut O) -> bool {
        self.interpolate::<Nearest>(point, out)
    }
}

impl<I: Row<Q, D>, O: Row<Q, C>, const D: usize, const C: usize, Q: Float>
    Table<'_, I, O, D, C, Q>
{
    /// Interpolate all channels in coherent units.
    #[inline]
    pub fn sample(&self, point: &I, out: &mut O) -> bool {
        self.interpolate::<Linear>(point, out)
    }
}

/// A compact f32 table for uniform, interleaved assets. Validating this
/// layout up front removes knot and channel layout checks from every lookup.
pub struct UniformTable<'a, I, O, const D: usize, const C: usize> {
    pub(crate) lut: crate::Lut<'a, D, C>,
    schema: PhantomData<fn(I) -> O>,
}

impl<'a, I: Row<f32, D>, O: Row<f32, C>, const D: usize, const C: usize>
    UniformTable<'a, I, O, D, C>
{
    /// Generate the same asset as [Table::encode].
    #[cfg(feature = "std")]
    pub fn encode(
        min: I,
        max: I,
        counts: [u32; D],
        measure: impl FnMut(I) -> O,
    ) -> Result<Vec<u8>, &'static str> {
        Table::<I, O, D, C>::encode(min, max, counts, measure)
    }
    /// Validate the schema and layout once before entering the control loop.
    pub fn from_bytes(bytes: &'a [u8]) -> Result<Self, &'static str> {
        let image = Table::<I, O, D, C>::from_bytes(bytes)?.image;
        Ok(Self {
            lut: image.into_uniform()?,
            schema: PhantomData,
        })
    }
    /// Borrow one output channel while retaining the input axes and units.
    pub fn channel<const K: usize>(&self) -> Table<'a, I, [O::Unit; 1], D, 1>
    where
        O: Column<K>,
        O::Unit: Quantity<Scalar = f32>,
    {
        Table {
            image: self.lut.channel::<K>(),
            schema: PhantomData,
        }
    }

    /// Inclusive bounds and node count on axis A.
    #[inline]
    pub fn axis<const A: usize>(&self) -> (I::Unit, I::Unit, u32)
    where
        I: Column<A>,
        I::Unit: Quantity<Scalar = f32>,
    {
        const {
            assert!(A < D);
        }
        let axis = self.lut.axes[A];
        (
            I::Unit::from_coherent(axis.min),
            I::Unit::from_coherent(axis.max),
            axis.count,
        )
    }
    /// Interpolate directly into the typed output using the uniform kernel.
    #[inline]
    pub fn sample(&self, point: &I, out: &mut O) -> bool {
        self.lut
            .interpolate_into::<Linear>(|i| point.read(i), &mut Output(out))
    }
}

/// Shared search space for physical fields on uniform or irregular axes.
pub struct PhysicalGrid<'a, I, const D: usize, Q = f32> {
    grid: crate::Grid<'a, Q, D>,
    marker: PhantomData<fn(I)>,
}

/// Borrowed quantity rows with the last axis varying fastest.
pub struct PhysicalField<'a, I, O, const D: usize, const C: usize, Q = f32> {
    grid: &'a PhysicalGrid<'a, I, D, Q>,
    nodes: &'a [O],
}

/// A search result shared by fields on the same physical grid.
pub struct PhysicalCell<'a, I, const D: usize, Q = f32> {
    cell: crate::Cell<'a, Q, D>,
    marker: PhantomData<fn(I)>,
}

impl<'a, I: Axes<'a, Q, D>, const D: usize, Q: Float> PhysicalGrid<'a, I, D, Q> {
    pub fn new(axes: I::Spacings) -> Result<Self, &'static str> {
        Ok(Self {
            grid: crate::Grid::new(I::axes(axes))?,
            marker: PhantomData,
        })
    }
    pub fn bind<'b, O: Row<Q, C>, const C: usize>(
        &'b self,
        nodes: &'b [O],
    ) -> Result<PhysicalField<'b, I, O, D, C, Q>, &'static str> {
        if C == 0 || nodes.len() != self.grid.size {
            return Err("Invalid LUT field shape");
        }
        Ok(PhysicalField { grid: self, nodes })
    }
    pub fn locate(&self, point: &I) -> Option<PhysicalCell<'_, I, D, Q>> {
        Some(PhysicalCell {
            cell: self.grid.locate_with(|i| point.read(i))?,
            marker: PhantomData,
        })
    }
    #[cfg(feature = "std")]
    pub fn encode_with<O: Row<Q, C>, const C: usize>(
        &self,
        layout: crate::Layout<D>,
        measure: impl FnMut(I) -> O,
    ) -> Result<Vec<u8>, &'static str> {
        Table::<'_, I, O, D, C, Q>::encode_grid(&self.grid, layout, measure)
    }
}

impl<I, const D: usize, Q: Float> PhysicalCell<'_, I, D, Q> {
    pub fn interpolate<M: Policy<Q, Q, D>, O: Row<Q, C>, const C: usize>(
        &self,
        field: &PhysicalField<'_, I, O, D, C, Q>,
        out: &mut O,
    ) -> Result<(), &'static str> {
        if !core::ptr::eq(self.cell.grid, &field.grid.grid) {
            return Err("Field belongs to a different grid");
        }
        M::reduce(
            self.cell.base,
            &self.cell.grid.strides,
            &self.cell.fractions,
            |n, c| field.nodes[n].read(c),
            &mut Output(out),
        );
        Ok(())
    }
    pub fn sample<O: Row<Q, C>, const C: usize>(
        &self,
        field: &PhysicalField<'_, I, O, D, C, Q>,
        out: &mut O,
    ) -> Result<(), &'static str> {
        self.interpolate::<Linear, _, C>(field, out)
    }
}

impl<I: Row<Q, D>, O: Row<Q, C>, const D: usize, const C: usize, Q: Float>
    Table<'_, I, O, D, C, Q>
{
    /// Compute values and all coherent partials in a single pass.
    pub fn sample_with_jacobian(
        &self,
        point: &I,
        out: &mut O,
        jacobian: &mut crate::Jacobian<I, O, D, C, Q>,
    ) -> bool {
        self.image
            .differentiate(|i| point.read(i), &mut Output(out), &mut jacobian.values)
    }
}

impl<I, const D: usize, Q: Float> PhysicalCell<'_, I, D, Q> {
    /// Reuse the search to differentiate a field on the same grid.
    pub fn sample_with_jacobian<O: Row<Q, C>, const C: usize>(
        &self,
        field: &PhysicalField<'_, I, O, D, C, Q>,
        out: &mut O,
        jacobian: &mut crate::Jacobian<I, O, D, C, Q>,
    ) -> Result<(), &'static str> {
        let cell = &self.cell;
        if !core::ptr::eq(cell.grid, &field.grid.grid) {
            return Err("Field belongs to a different grid");
        }
        let widths = core::array::from_fn(|i| {
            let axis = cell.grid.axes[i];
            axis.width((cell.base / cell.grid.strides[i]) % axis.count())
        });
        crate::jacobian::reduce(
            cell.base,
            &cell.grid.strides,
            &cell.fractions,
            &widths,
            |n, c| field.nodes[n].read(c),
            &mut Output(out),
            &mut jacobian.values,
        );
        Ok(())
    }
}
