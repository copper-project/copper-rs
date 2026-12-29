//! Static reduction over a located grid cell.

/// Interpolate between neighboring samples in proportion to the distance along each axis.
pub struct Linear;
/// Return the value at the closest grid point. Exact midpoints select the lower index.
pub struct Nearest;

/// A rule for computing outputs from nearby samples and the query position.
pub trait Policy<Q, T, const D: usize> {
    #[doc(hidden)]
    fn reduce<const C: usize>(
        base: usize,
        strides: &[usize; D],
        fractions: &[Q; D],
        read: impl Fn(usize, usize) -> T,
        out: &mut [T; C],
    );
}

impl<Q: crate::Float, T: Copy, const D: usize> Policy<Q, T, D> for Nearest {
    #[inline]
    fn reduce<const C: usize>(
        mut base: usize,
        strides: &[usize; D],
        fractions: &[Q; D],
        read: impl Fn(usize, usize) -> T,
        out: &mut [T; C],
    ) {
        for i in 0..D {
            base += usize::from(fractions[i] > Q::HALF) * strides[i];
        }
        for (c, value) in out.iter_mut().enumerate() {
            *value = read(base, c);
        }
    }
}

impl<Q: crate::Float, const D: usize> Policy<Q, Q, D> for Linear {
    #[inline]
    fn reduce<const C: usize>(
        base: usize,
        strides: &[usize; D],
        fractions: &[Q; D],
        read: impl Fn(usize, usize) -> Q,
        out: &mut [Q; C],
    ) {
        out.fill(Q::ZERO);
        for corner in 0..1usize << D {
            let mut weight = Q::ONE;
            let mut offset = base;
            for (i, &t) in fractions.iter().enumerate() {
                if corner & (1 << i) == 0 {
                    weight *= Q::ONE - t;
                } else {
                    weight *= t;
                    offset += strides[i];
                }
            }
            for (c, value) in out.iter_mut().enumerate() {
                *value += weight * read(offset, c);
            }
        }
    }
}

/// Chooses whether to blend or select the nearest sample along one axis.
trait AxisPolicy {
    const BLEND: bool;
}
impl AxisPolicy for Linear {
    const BLEND: bool = true;
}
impl AxisPolicy for Nearest {
    const BLEND: bool = false;
}

// Expand the axis decisions so every policy test is a compile-time constant.
macro_rules! mixed {
    ($d:literal,$($a:ident:$i:literal),+) => {
        impl<Q:crate::Float,$($a:AxisPolicy),+> Policy<Q,Q,$d> for ($($a,)+) {
            #[inline]
            fn reduce<const C:usize>(mut base:usize,strides:&[usize;$d],fractions:&[Q;$d],read:impl Fn(usize,usize)->Q,out:&mut[Q;C]){
                let mut corners=1usize;
                $(if $a::BLEND{corners*=2;}else{base+=usize::from(fractions[$i]>Q::HALF)*strides[$i];})+
                out.fill(Q::ZERO);
                for corner in 0..corners{
                    let mut bits=corner;
                    let mut offset=base;
                    let mut weight=Q::ONE;
                    $(if $a::BLEND{
                        let t=fractions[$i];
                        if bits&1==0{weight*=Q::ONE-t;}else{weight*=t;offset+=strides[$i];}
                        bits>>=1;
                    })+
                    let _=bits;
                    for (c,value) in out.iter_mut().enumerate(){*value+=weight*read(offset,c);}
                }
            }
        }
    };
}
mixed!(1,A:0);
mixed!(2,A:0,B:1);
mixed!(3,A:0,B:1,F:2);
mixed!(4,A:0,B:1,F:2,G:3);
mixed!(5,A:0,B:1,F:2,G:3,H:4);
mixed!(6,A:0,B:1,F:2,G:3,H:4,I:5);
mixed!(7,A:0,B:1,F:2,G:3,H:4,I:5,J:6);
mixed!(8,A:0,B:1,F:2,G:3,H:4,I:5,J:6,K:7);
