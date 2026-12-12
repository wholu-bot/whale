//! Notify events, ported from `Events.cpp`.

use crate::skeleton::{AnimEvent, AnimEventKind, Clip};

fn in_window(time: f32, begin: f32, end: f32, include_start: bool, include_end: bool) -> bool {
    let after = if include_start {
        time >= begin
    } else {
        time > begin
    };
    let before = if include_end { time <= end } else { time < end };
    after && before
}

fn append_instant(
    clip: &Clip,
    begin: f32,
    end: f32,
    inc_s: bool,
    inc_e: bool,
    out: &mut Vec<AnimEvent>,
) {
    for ev in &clip.events {
        if ev.duration > 0.0 {
            continue;
        }
        if in_window(ev.time, begin, end, inc_s, inc_e) {
            let mut c = *ev;
            c.kind = AnimEventKind::Notify;
            out.push(c);
        }
    }
}

fn state_start_crossed(time: f32, prev: f32, curr: f32, wrapped: bool, dur: f32) -> bool {
    if wrapped {
        in_window(time, prev, dur, true, false) || in_window(time, 0.0, curr, true, false)
    } else {
        in_window(time, prev, curr, true, false)
    }
}
fn state_end_crossed(time: f32, prev: f32, curr: f32, wrapped: bool, dur: f32) -> bool {
    if wrapped {
        in_window(time, prev, dur, false, true) || in_window(time, 0.0, curr, true, true)
    } else {
        in_window(time, prev, curr, false, true)
    }
}

pub fn sort_events(events: &mut [AnimEvent]) {
    events.sort_by(|a, b| {
        a.time
            .partial_cmp(&b.time)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| (a.kind as u8).cmp(&(b.kind as u8)))
    });
}

pub fn append_events(clip: &Clip, previous_time: f32, current_time: f32, out: &mut Vec<AnimEvent>) {
    if !(clip.duration > 0.0) {
        return;
    }
    let wrapped = clip.loop_ && current_time < previous_time;
    if wrapped {
        append_instant(clip, previous_time, clip.duration, false, true, out);
        append_instant(clip, 0.0, current_time, true, true, out);
    } else {
        append_instant(clip, previous_time, current_time, false, true, out);
    }
    for ev in &clip.events {
        if !(ev.duration > 0.0) {
            continue;
        }
        let begin = ev.time.max(0.0);
        let finish = (ev.time + ev.duration).min(clip.duration);
        if !(finish > begin) {
            continue;
        }
        if state_start_crossed(begin, previous_time, current_time, wrapped, clip.duration) {
            let mut c = *ev;
            c.time = begin;
            c.kind = AnimEventKind::NotifyStateBegin;
            out.push(c);
        }
        if state_end_crossed(finish, previous_time, current_time, wrapped, clip.duration) {
            let mut c = *ev;
            c.time = finish;
            c.kind = AnimEventKind::NotifyStateEnd;
            out.push(c);
        }
        let mut tick_time = 0.0f32;
        let mut tick = false;
        let mut consider = |wb: f32, we: f32| {
            if we > wb && we > begin && wb < finish {
                tick = true;
                tick_time = we.min(finish);
            }
        };
        if wrapped {
            consider(previous_time, clip.duration);
            consider(0.0, current_time);
        } else {
            consider(previous_time, current_time);
        }
        if tick {
            let mut c = *ev;
            c.time = tick_time;
            c.kind = AnimEventKind::NotifyStateTick;
            out.push(c);
        }
    }
    sort_events(out);
}

pub fn collect_events(
    clip: &Clip,
    previous_time: f32,
    current_time: f32,
    out: &mut Vec<AnimEvent>,
) {
    out.clear();
    append_events(clip, previous_time, current_time, out);
}

pub fn has_notify_state(clip: &Clip) -> bool {
    clip.events.iter().any(|e| e.duration > 0.0)
}
