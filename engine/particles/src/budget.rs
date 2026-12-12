//! Global particle budget, ported from `ParticleBudget.cpp`.

#[derive(Clone, Copy, Debug)]
pub struct ParticleBudgetLimits {
    pub max_total: u32,
    pub max_per_emitter: u32,
}
impl Default for ParticleBudgetLimits {
    fn default() -> Self {
        Self {
            max_total: 10000,
            max_per_emitter: 0,
        }
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct ParticleBudgetRequest {
    pub requested: u32,
    pub minimum: u32,
    pub priority: u32,
    pub max_per_emitter: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ParticleBudget {
    pub limits: ParticleBudgetLimits,
}
impl ParticleBudget {
    pub fn new(limits: ParticleBudgetLimits) -> Self {
        Self { limits }
    }
    fn per_emitter_cap(&self, request: &ParticleBudgetRequest) -> u32 {
        let fallback = if self.limits.max_per_emitter == 0 {
            u32::MAX
        } else {
            self.limits.max_per_emitter
        };
        if request.max_per_emitter == 0 {
            fallback
        } else {
            request.max_per_emitter.min(fallback)
        }
    }
    pub fn allocate(&self, requests: &[ParticleBudgetRequest]) -> Vec<u32> {
        let mut result = vec![0u32; requests.len()];
        if requests.is_empty() || self.limits.max_total == 0 {
            return result;
        }
        let mut order: Vec<usize> = (0..requests.len()).collect();
        order.sort_by(|&a, &b| {
            requests[b]
                .priority
                .cmp(&requests[a].priority)
                .then_with(|| a.cmp(&b))
        });
        let mut remaining = self.limits.max_total;
        for &index in &order {
            if remaining == 0 {
                break;
            }
            let request = &requests[index];
            let floor = request.minimum.min(request.requested);
            let grant = floor.min(self.per_emitter_cap(request)).min(remaining);
            result[index] = grant;
            remaining -= grant;
        }
        for &index in &order {
            if remaining == 0 {
                break;
            }
            let request = &requests[index];
            let cap = self.per_emitter_cap(request);
            let already = result[index];
            if already >= request.requested || already >= cap {
                continue;
            }
            let wanted = request.requested.min(cap) - already;
            let grant = wanted.min(remaining);
            result[index] = already + grant;
            remaining -= grant;
        }
        result
    }
}
