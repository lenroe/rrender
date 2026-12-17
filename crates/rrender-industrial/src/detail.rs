use std::cell::Cell;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Detail {
    #[default]
    Full,
    Hidden,
    Plain,
}

thread_local! {
    static AMBIENT: Cell<Detail> = const { Cell::new(Detail::Full) };
}

impl Detail {
    pub fn ambient() -> Detail {
        AMBIENT.with(|d| d.get())
    }

    pub fn coarse(self) -> bool {
        self != Detail::Full
    }
}

pub fn scoped<T>(detail: Detail, f: impl FnOnce() -> T) -> T {
    struct Restore(Detail);
    impl Drop for Restore {
        fn drop(&mut self) {
            AMBIENT.with(|d| d.set(self.0));
        }
    }
    let _restore = Restore(AMBIENT.with(|d| d.replace(detail)));
    f()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scopes_nest_and_restore() {
        assert_eq!(Detail::ambient(), Detail::Full);
        let inner = scoped(Detail::Hidden, || {
            assert!(Detail::ambient().coarse());
            let full = scoped(Detail::Full, Detail::ambient);
            (full, Detail::ambient())
        });
        assert_eq!(inner, (Detail::Full, Detail::Hidden));
        assert_eq!(Detail::ambient(), Detail::Full);
        assert!(std::panic::catch_unwind(|| scoped(Detail::Plain, || panic!("restored"))).is_err());
        assert_eq!(Detail::ambient(), Detail::Full);
    }
}
