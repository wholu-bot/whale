//! Host-call registry. Ported from Host.h and the demo-host surface in Host.cpp.

use crate::types::{Type, Value};
use std::cell::Cell;
use std::rc::Rc;

// ---- host registry ---------------------------------------------------------

pub struct HostCallContext<'a> {
    pub strings: &'a [String],
}

pub type HostCallback = dyn Fn(&HostCallContext<'_>, &[Value]) -> Result<Value, String>;

#[derive(Clone)]
pub struct HostFunction {
    pub name: String,
    pub parameters: Vec<Type>,
    pub return_type: Type,
    pub callback: Rc<HostCallback>,
}

#[derive(Clone)]
pub struct HostRegistry {
    functions: Rc<std::cell::RefCell<Vec<HostFunction>>>,
    generation: Rc<Cell<u64>>,
}

impl Default for HostRegistry {
    fn default() -> Self {
        Self {
            functions: Rc::new(std::cell::RefCell::new(Vec::new())),
            generation: Rc::new(Cell::new(0)),
        }
    }
}

impl HostRegistry {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add(
        &self,
        name: impl Into<String>,
        parameters: Vec<Type>,
        return_type: Type,
        callback: impl Fn(&HostCallContext<'_>, &[Value]) -> Result<Value, String> + 'static,
    ) -> bool {
        let name = name.into();
        if self
            .functions
            .borrow()
            .iter()
            .any(|function| function.name == name)
        {
            return false;
        }
        self.functions.borrow_mut().push(HostFunction {
            name,
            parameters,
            return_type,
            callback: Rc::new(callback),
        });
        self.generation.set(self.generation.get() + 1);
        true
    }

    pub fn clear(&self) {
        self.functions.borrow_mut().clear();
        self.generation.set(self.generation.get() + 1);
    }

    #[must_use]
    pub fn generation(&self) -> u64 {
        self.generation.get()
    }

    #[must_use]
    pub fn size(&self) -> usize {
        self.functions.borrow().len()
    }

    pub(crate) fn find(&self, name: &str) -> Option<HostFunction> {
        self.functions
            .borrow()
            .iter()
            .find(|function| function.name == name)
            .cloned()
    }
}
