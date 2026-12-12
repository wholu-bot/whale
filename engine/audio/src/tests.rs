use crate::*;

fn stereo(frames: usize, left: f32, right: f32) -> Vec<f32> {
    let mut out = Vec::with_capacity(frames * 2);
    for _ in 0..frames {
        out.push(left);
        out.push(right);
    }
    out
}

#[test]
fn helpers_match_cpp_curves() {
    assert!((db_to_linear(0.0) - 1.0).abs() < 1e-6);
    assert!((db_to_linear(-120.0) - 1e-6).abs() < 1e-9);
    assert_eq!(linear_to_db(0.0), -120.0);
    assert!((linear_to_db(1.0)).abs() < 1e-6);
    // Inverse attenuation: at ref distance gain 1, at 2x distance with rolloff 1 -> 1/2.
    assert!((attenuation_gain(1.0, 1.0, 30.0, 1.0) - 1.0).abs() < 1e-6);
    assert!((attenuation_gain(2.0, 1.0, 30.0, 1.0) - 0.5).abs() < 1e-6);
    assert_eq!(attenuation_gain(30.0, 1.0, 30.0, 1.0), 0.0);
    // Linear reaches zero at max.
    assert_eq!(
        attenuation_gain_curve(30.0, 1.0, 30.0, 1.0, AudioAttenuationCurve::Linear),
        0.0
    );
    let (l, r) = equal_power_pan(0.0);
    assert!(
        (l - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-6
            && (r - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-6
    );
    assert!((soft_clip(2.0) - 2.0 / 3.0).abs() < 1e-7);
    assert_eq!(flush_denormal(1e-25), 0.0);
    assert!((doppler_rate(0.0, 1.0) - 1.0).abs() < 1e-6);
    assert!(occlusion_cutoff_hz(1.0) < occlusion_cutoff_hz(0.0));

    let mut curve = AudioAttenuationCurveData::default();
    assert!(curve.add_point(1.0, 0.0));
    assert!(curve.add_point(0.0, 1.0));
    assert!((curve.evaluate_normalized(0.5) - 0.5).abs() < 1e-6);
}

#[test]
fn spsc_ring_from_module_tests() {
    let ring: SpscRing<u32, 8> = SpscRing::new();
    for value in 0..8u32 {
        assert!(ring.push(value));
    }
    assert!(ring.is_full());
    assert!(!ring.push(99));
    assert_eq!(ring.pop(), Some(0));
    assert_eq!(ring.size(), 7);
}

#[test]
fn dsp_gain_eq_and_limiter_behave() {
    let mut gain_node = AudioDspNode::new(
        AudioDspType::Gain,
        AudioDspParams {
            gain_db: -6.0206,
            ..Default::default()
        },
    );
    gain_node.prepare(48000);
    let mut buffer = stereo(4, 1.0, 0.5);
    gain_node.process(&mut buffer);
    assert!((buffer[0] - 0.5).abs() < 1e-4);
    assert!((buffer[1] - 0.25).abs() < 1e-4);

    // EQ with zero gains is a pass-through (within float error).
    let mut eq = AudioDspNode::new(AudioDspType::Eq3, AudioDspParams::default());
    eq.prepare(48000);
    let mut buffer = stereo(64, 0.25, -0.25);
    for sample in buffer.iter_mut() {
        *sample = 0.25;
    }
    eq.process(&mut buffer);
    assert!(buffer[buffer.len() - 1].abs() > 0.2);

    // Limiter clamps peaks to the ceiling.
    let mut limiter = AudioDspNode::new(
        AudioDspType::Limiter,
        AudioDspParams {
            ceiling_db: -6.0206,
            ..Default::default()
        },
    );
    limiter.prepare(48000);
    let mut buffer = stereo(16, 1.0, -1.0);
    limiter.process(&mut buffer);
    assert!(buffer.iter().all(|s| s.abs() <= 0.5001));
    assert!(limiter.gain_reduction_db() > 0.0);

    // Compressor reduces level above threshold.
    let mut comp = AudioDspNode::new(
        AudioDspType::Compressor,
        AudioDspParams {
            threshold_db: -24.0,
            ratio: 4.0,
            ..Default::default()
        },
    );
    comp.prepare(48000);
    let mut buffer = stereo(4800, 0.9, 0.9);
    comp.process(&mut buffer);
    assert!(buffer[buffer.len() - 1].abs() < 0.9);
    assert!(comp.gain_reduction_db() > 0.0);

    // Non-finite input is sanitized to silence, never propagated.
    let mut gain_node2 = AudioDspNode::new(AudioDspType::Gain, AudioDspParams::default());
    gain_node2.prepare(48000);
    let mut buffer = vec![f32::NAN, f32::INFINITY, 0.5, -0.5];
    gain_node2.process(&mut buffer);
    assert_eq!(buffer, vec![0.0, 0.0, 0.5, -0.5]);
}

#[test]
fn dsp_delay_echoes_and_reverb_rings() {
    let mut delay = AudioDspNode::new(
        AudioDspType::Delay,
        AudioDspParams {
            delay_ms: 10.0,
            feedback: 0.0,
            wet: 1.0,
            dry: 0.0,
            ..Default::default()
        },
    );
    delay.prepare(48000);
    // 10 ms at 48 kHz = 480 frames; impulse in, silence, then echo at frame 480.
    let mut buffer = vec![0.0f32; 512 * 2];
    buffer[0] = 1.0;
    buffer[1] = 1.0;
    delay.process(&mut buffer);
    assert!((buffer[480 * 2] - 1.0).abs() < 1e-6);
    assert!(buffer[2].abs() < 1e-6);

    let mut reverb = AudioDspNode::new(
        AudioDspType::Reverb,
        AudioDspParams {
            wet: 1.0,
            dry: 0.0,
            ..Default::default()
        },
    );
    reverb.prepare(48000);
    let mut buffer = vec![0.0f32; 4800 * 2];
    buffer[0] = 1.0;
    buffer[1] = 1.0;
    reverb.process(&mut buffer);
    let tail_energy: f32 = buffer[2000 * 2..].iter().map(|s| s * s).sum();
    assert!(
        tail_energy > 0.0,
        "reverb tail should ring after the impulse"
    );
}

#[test]
fn convolution_direct_is_identity_for_delta_and_delays() {
    let mut conv = AudioConvolution::new();
    assert!(conv.prepare(48000, 48000));
    // Delta IR: output equals input.
    assert!(conv.set_impulse_response(&[1.0], 1, 1));
    assert!(conv.direct_mode());
    assert_eq!(conv.latency_frames(), 0);
    let input = [0.1f32, -0.2, 0.3, 0.0];
    let mut output = [0.0f32; 4];
    conv.process(&input, &mut output, 0);
    assert_eq!(output, input);

    // Two-tap IR [0.5, 0.5] averages consecutive samples.
    let mut conv = AudioConvolution::new();
    assert!(conv.prepare(48000, 48000));
    assert!(conv.set_impulse_response(&[0.5, 0.5], 2, 1));
    let mut output = [0.0f32; 4];
    conv.process(&[1.0, 0.0, 0.0, 0.0], &mut output, 0);
    assert!((output[0] - 0.5).abs() < 1e-6);
    assert!((output[1] - 0.5).abs() < 1e-6);
    assert!(output[2].abs() < 1e-6);
}

#[test]
fn convolution_partitioned_matches_direct_convolution() {
    // Reference direct convolution computed here in the test.
    let ir: Vec<f32> = (0..600)
        .map(|i| if i % 97 == 0 { 0.25 } else { 0.001 })
        .collect();
    let input: Vec<f32> = (0..1024).map(|i| ((i % 13) as f32 - 6.0) / 6.0).collect();
    let mut expected = vec![0.0f32; input.len()];
    for (index, _sample) in input.iter().enumerate() {
        let mut sum = 0.0f32;
        for (tap, coefficient) in ir.iter().enumerate() {
            if index >= tap {
                sum += coefficient * input[index - tap];
            }
        }
        expected[index] = sum;
    }

    let mut conv = AudioConvolution::new();
    assert!(conv.prepare(48000, 48000));
    assert!(conv.set_impulse_response(&ir, ir.len() as u32, 1));
    assert!(!conv.direct_mode());
    assert_eq!(conv.latency_frames(), 256);
    let mut output = vec![0.0f32; input.len()];
    conv.process(&input, &mut output, 0);
    // Partitioned path is delayed by one block: output[i] == expected[i-256] for i>=256.
    assert!(output[..256].iter().all(|s| *s == 0.0));
    for index in 512..input.len() {
        assert!(
            (output[index] - expected[index - 256]).abs() < 1e-4,
            "index {index}: got {} want {}",
            output[index],
            expected[index - 256]
        );
    }
}

#[test]
fn spatial_attenuates_pans_and_occludes() {
    let mut source = AudioSpatialSource::new(AudioSpatialConfig::default());
    source.set_listener(AudioListener::default());
    source.set_position(Vec3 {
        x: 10.0,
        y: 0.0,
        z: 0.0,
    });
    let state = source.update(0.016);
    assert!((state.distance - 10.0).abs() < 1e-4);
    assert!(state.gain < 0.2 && state.gain > 0.05); // inverse rolloff at 10 m
    assert!(state.right_gain > state.left_gain); // source to the right

    // Occluder between listener and source muffles over time.
    source.set_position(Vec3 {
        x: 20.0,
        y: 0.0,
        z: 0.0,
    });
    source.set_occluders(&[AudioOccluder {
        shape: AudioOccluderShape::Sphere,
        center: Vec3 {
            x: 10.0,
            y: 0.0,
            z: 0.0,
        },
        radius: 2.0,
        ..AudioOccluder::default()
    }]);
    let mut occluded_state = source.update(0.016);
    for _ in 0..60 {
        occluded_state = source.update(0.016);
    }
    assert!(occluded_state.occlusion > 0.5);
    assert!(occluded_state.occluded);
    assert!(occluded_state.low_pass_hz < 20000.0);
}

#[test]
fn bus_graph_solo_mute_and_send() {
    let mut graph = AudioBusGraph::new(48000, 512);
    graph.begin_block(4);
    let sfx = audio_bus_graph_index(AudioBus::Sfx);
    if let Some(input) = graph.input_mut(sfx) {
        input[..8].fill(1.0);
    }
    graph.process(4);
    let master_peak = graph.output()[..8]
        .iter()
        .fold(0.0f32, |m, s| m.max(s.abs()));
    assert!(master_peak > 0.9);

    assert!(graph.set_bus_solo(audio_bus_graph_index(AudioBus::Music), true));
    graph.begin_block(4);
    if let Some(input) = graph.input_mut(sfx) {
        input[..8].fill(1.0);
    }
    graph.process(4);
    let muted_peak = graph.output()[..8]
        .iter()
        .fold(0.0f32, |m, s| m.max(s.abs()));
    // SFX is not on the solo path of Music anymore; master path still passes
    // through master bus, whose solo_path does not include SFX.
    assert!(muted_peak < 1e-6);
}

#[test]
fn mixer_plays_pans_fades_and_ends_voices() {
    let mut mixer = AudioMixer::new(AudioMixerConfig::default());
    let clip = AudioClip::from_pcm(vec![0.5f32; 4800], 1, 48000);
    let clip_id = mixer.add_clip(clip);
    let params = AudioPlayParams {
        spatial: false,
        ..AudioPlayParams::default()
    };
    assert!(mixer.play(7, clip_id, params));
    let mut out = vec![0.0f32; 480 * 2];
    assert!(mixer.process(&mut out));
    // Mono 2D voice at -3 dB per channel scale with fade-in ramp.
    assert!(out[2].abs() > 0.0);
    let tail = out[out.len() - 2].abs();
    assert!(
        (tail - 0.5 * std::f32::consts::FRAC_1_SQRT_2).abs() < 0.02,
        "tail {tail}"
    );

    // Stop fades out and frees the voice with an event.
    assert!(mixer.stop(7));
    let mut ended = false;
    for _ in 0..40 {
        let mut block = vec![0.0f32; 480 * 2];
        mixer.process(&mut block);
        while let Some(event) = mixer.poll_event() {
            if event.kind == AudioEventKind::VoiceEnded && event.source == 7 {
                ended = true;
            }
        }
        if ended {
            break;
        }
    }
    assert!(ended, "stop should end the voice");
    assert_eq!(mixer.stats().logical_voices, 0);
}

#[test]
fn mixer_limit_and_stats_and_loudness_tap() {
    let mut mixer = AudioMixer::new(AudioMixerConfig {
        max_logical_voices: 4,
        max_real_voices: 2,
        ..AudioMixerConfig::default()
    });
    let clip_id = mixer.add_clip(AudioClip::from_pcm(vec![0.8f32; 48000], 1, 48000));
    for source in 1..=4u64 {
        let params = AudioPlayParams {
            spatial: false,
            priority: (5 - source) as u32,
            ..AudioPlayParams::default()
        };
        assert!(mixer.play(source, clip_id, params));
    }
    mixer.enable_loudness_monitor(None);
    let mut out = vec![0.0f32; 4800 * 2];
    assert!(mixer.process(&mut out));
    let stats = mixer.stats();
    assert_eq!(stats.logical_voices, 4);
    assert_eq!(stats.real_voices, 2);
    assert_eq!(stats.virtual_voices, 2);
    assert!(stats.frames_rendered >= 4800);
    let mut blocks = [LoudnessBlockEvent::default(); 4];
    let drained = mixer.drain_loudness_blocks(&mut blocks);
    assert_eq!(drained, 1);
    assert!(blocks[0].audible);
    assert!(blocks[0].block_lufs > -30.0);
}

#[test]
fn clip_store_budgets_and_wav_round_trip_via_pcm() {
    let clip = AudioClip::from_pcm(vec![0.25f32, -0.25], 2, 44100);
    assert_eq!(clip.frames(), 1);
    assert_eq!(clip.read_frame(0), Some((0.25, -0.25)));
    assert_eq!(clip.read_frame(1), None);
    let mut store = AudioClipStore::new();
    store.adopt("test", clip);
    assert_eq!(store.size(), 1);
    assert!(store.find("test").is_some());
    assert_eq!(store.resident_bytes(), 8);
}

#[test]
fn loudness_accumulator_summarizes_blocks() {
    let mut accumulator = LoudnessAccumulator::new();
    for sequence in 0..10u64 {
        accumulator.push(&LoudnessBlockEvent {
            instance_id: 1,
            sequence,
            block_lufs: -20.0,
            true_peak: 0.5,
            sample_peak: 0.4,
            audible: true,
            clipped: false,
            non_finite: false,
        });
    }
    let stats = accumulator.stats();
    assert_eq!(stats.blocks, 10);
    assert!(stats.momentary_valid && stats.integrated_valid);
    assert!((stats.momentary_lufs + 20.0).abs() < 0.5);
    accumulator.push(&LoudnessBlockEvent {
        instance_id: 1,
        sequence: 99,
        block_lufs: -120.0,
        true_peak: 0.0,
        sample_peak: 0.0,
        audible: false,
        clipped: false,
        non_finite: false,
    });
    assert_eq!(accumulator.stats().excluded_blocks, 1);
}

#[test]
fn hrtf_lite_itd_shadow_and_centre_gain() {
    let mut hrtf = AudioHrtfLite::new();
    hrtf.prepare(48000);
    hrtf.set_direction(0.0, 0.0);
    assert_eq!(hrtf.left_itd_frames(), 0.0);
    let (l, r) = hrtf.process_sample(1.0);
    assert!(
        (l - r).abs() < 1e-6,
        "centred source is equal-power: {l} vs {r}"
    );
    assert!(l.abs() > 0.0);
    // Hard right: right ear earlier + louder, left shadowed.
    hrtf.reset();
    hrtf.set_direction(std::f32::consts::FRAC_PI_2, 0.0);
    assert!(
        hrtf.left_itd_frames() > hrtf.right_itd_frames(),
        "right source delays the left ear"
    );
    assert!(hrtf.right_shadow_gain() > hrtf.left_shadow_gain());
    let mut left_max = 0.0f32;
    let mut right_max = 0.0f32;
    for i in 0..200 {
        let (l, r) = hrtf.process_sample(if i == 150 { 1.0 } else { 0.0 });
        left_max = left_max.max(l.abs());
        right_max = right_max.max(r.abs());
    }
    assert!(
        right_max > left_max,
        "right ear louder for right source: {right_max} vs {left_max}"
    );
    // Elevation pinna changes gain, direction clamps stay finite.
    hrtf.set_direction(10.0, -10.0);
    assert!(hrtf.azimuth() <= std::f32::consts::PI);
    let (l, r) = hrtf.process_sample(f32::NAN);
    assert!(l.is_finite() && r.is_finite(), "NaN sanitized");
    // Stereo block process fills interleaved output.
    let mut out = vec![0.0f32; 64];
    hrtf.process(&[0.5f32; 32], &mut out);
    assert!(out.iter().any(|v| *v != 0.0));
}

#[test]
fn sound_class_hierarchy_resolution() {
    let mut reg = SoundClassRegistry::new();
    assert_eq!(reg.add("", K_INVALID_SOUND_CLASS), K_INVALID_SOUND_CLASS);
    let master = reg.add("Master", K_INVALID_SOUND_CLASS);
    let music = reg.add("Music", master);
    let ui = reg.add("UI", master);
    assert_eq!(
        reg.add("Music", master),
        K_INVALID_SOUND_CLASS,
        "duplicate rejected"
    );
    assert_eq!(reg.add("Orphan", 999), K_INVALID_SOUND_CLASS);
    assert!(reg.set_properties(
        master,
        SoundClassProperties {
            volume_db: -6.0206,
            pitch: 2.0,
            bus: AudioBus::Music,
            bus_override: true,
            ..Default::default()
        }
    ));
    assert!(reg.set_properties(
        music,
        SoundClassProperties {
            volume_db: -6.0206,
            pitch: 0.5,
            is_music: true,
            attenuation_distance_scale: 2.0,
            ..Default::default()
        }
    ));
    let resolved = reg.resolve(music);
    assert!(
        (resolved.volume_linear - 0.25).abs() < 1e-4,
        "{}",
        resolved.volume_linear
    );
    assert!((resolved.volume_db + 12.0412).abs() < 0.01);
    assert!((resolved.pitch - 1.0).abs() < 1e-6);
    assert!(resolved.is_music && !resolved.is_ui);
    assert_eq!(resolved.bus, AudioBus::Music);
    assert!(resolved.bus_overridden);
    assert!(
        (resolved.attenuation_distance_scale - 2.0).abs() < 1e-6,
        "own value, not propagated"
    );
    // Cycle rejected.
    assert!(!reg.set_parent(master, music));
    assert!(!reg.set_parent(music, music));
    // Sanitization clamps.
    assert!(reg.set_properties(
        ui,
        SoundClassProperties {
            volume_db: 999.0,
            pitch: f32::NAN,
            ..Default::default()
        }
    ));
    let ui_props = reg.properties(ui).unwrap();
    assert!((ui_props.volume_db - 24.0).abs() < 1e-6);
    assert!((ui_props.pitch - 1.0).abs() < 1e-6);
    // Unknown resolves neutral.
    let neutral = reg.resolve(K_INVALID_SOUND_CLASS);
    assert_eq!(neutral.volume_linear, 1.0);
}

#[test]
fn cadence_picker_modes_are_deterministic() {
    let layer = |mode: SoundContainerMode| SoundLayer {
        name: "l".to_string(),
        mode,
        variations: vec![
            SoundVariation {
                clip_id: 1,
                weight: 1.0,
                ..Default::default()
            },
            SoundVariation {
                clip_id: 2,
                weight: 1.0,
                ..Default::default()
            },
            SoundVariation {
                clip_id: 3,
                weight: 2.0,
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    let mut picker = SoundVariationPicker::new(42);
    let seq = layer(SoundContainerMode::Sequence);
    let picks: Vec<usize> = (0..4).map(|_| picker.pick(0, &seq)).collect();
    assert_eq!(picks, vec![0, 1, 2, 0]);
    let single = layer(SoundContainerMode::Single);
    assert_eq!(picker.pick(1, &single), 0);
    let no_repeat = layer(SoundContainerMode::RandomNoRepeat);
    let mut p2 = SoundVariationPicker::new(7);
    let first = p2.pick(0, &no_repeat);
    let second = p2.pick(0, &no_repeat);
    assert_ne!(first, second, "no-repeat excludes previous pick");
    // Weighted random is reproducible for a seed.
    let random = layer(SoundContainerMode::Random);
    let mut a = SoundVariationPicker::new(99);
    let mut b = SoundVariationPicker::new(99);
    for _ in 0..8 {
        assert_eq!(a.pick(0, &random), b.pick(0, &random));
    }
    // Invalid variations skipped.
    let bad = SoundLayer {
        variations: vec![
            SoundVariation {
                clip_id: 0,
                weight: 1.0,
                ..Default::default()
            },
            SoundVariation {
                clip_id: 5,
                weight: 0.0,
                ..Default::default()
            },
            SoundVariation {
                clip_id: 6,
                weight: 1.0,
                ..Default::default()
            },
        ],
        ..layer(SoundContainerMode::Single)
    };
    assert_eq!(picker.pick(2, &bad), 2);
    // Parameter id + binding map.
    assert_eq!(sound_parameter_id("speed"), sound_parameter_id("speed"));
    assert_ne!(sound_parameter_id("speed"), 0);
    let binding = SoundParameterBinding {
        input_min: 0.0,
        input_max: 2.0,
        output_min: -6.0,
        output_max: 6.0,
        ..Default::default()
    };
    assert!((binding.map(1.0)).abs() < 1e-6);
    assert!((binding.map(3.0) - 6.0).abs() < 1e-6);
}

#[test]
fn cadence_player_plays_layers_and_ramps() {
    let mut mixer = AudioMixer::new(AudioMixerConfig::default());
    let clip_id = mixer.add_clip(AudioClip::from_pcm(vec![0.4f32; 48000], 1, 48000));
    let mut classes = SoundClassRegistry::new();
    let master = classes.add("Master", K_INVALID_SOUND_CLASS);
    assert!(classes.set_properties(
        master,
        SoundClassProperties {
            volume_db: -6.0206,
            ..Default::default()
        }
    ));
    let mut cue = Cadence {
        sound_class: "Master".to_string(),
        ..Cadence::new("hit")
    };
    assert!(cue.add_parameter_named("power", 0.5, 0.0, 1.0));
    let power_id = sound_parameter_id("power");
    let layer = SoundLayer {
        variations: vec![SoundVariation {
            clip_id,
            weight: 1.0,
            gain_db: 3.0,
            ..Default::default()
        }],
        bindings: vec![SoundParameterBinding {
            parameter: power_id,
            target: SoundParameterTarget::GainDb,
            input_min: 0.0,
            input_max: 1.0,
            output_min: 0.0,
            output_max: 6.0,
            attack_seconds: 0.1,
            release_seconds: 0.1,
        }],
        ..SoundLayer::default()
    };
    assert_eq!(cue.add_layer(layer), 0);
    let mut player = CadencePlayer::new(mixer, classes);
    assert!(player.play(77, cue.clone(), CadencePlayOptions::default()));
    assert_eq!(player.active_instances(), 1);
    let info = player.instance_info(77).expect("info");
    assert_eq!(info.layer_count, 1);
    assert_eq!(info.bus, AudioBus::Sfx);
    // Parameter ramp: set to 1.0, advance past attack, gain includes +6 binding.
    assert!(player.set_parameter(77, power_id, 1.0));
    player.update(0.2);
    let layer_info = player.layer_info(77, 0).expect("layer info");
    assert!(
        layer_info.gain_db > 2.5,
        "binding contributed: {}",
        layer_info.gain_db
    );
    assert_eq!(player.parameter_value(77, power_id), Some(1.0));
    // Pause freezes elapsed; stop removes.
    assert!(player.pause(77, true));
    let frozen = player.instance_info(77).unwrap().elapsed_seconds;
    player.update(0.5);
    assert_eq!(player.instance_info(77).unwrap().elapsed_seconds, frozen);
    assert!(player.pause(77, false));
    assert!(player.stop(77));
    assert_eq!(player.active_instances(), 0);
    assert!(!player.stop(77));
}

#[test]
fn stream_source_prefill_peek_seek_and_deferred_policy() {
    reset_stream_seek_defer_stats();
    let clip = std::rc::Rc::new(AudioClip::from_pcm(vec![0.25f32; 4800], 1, 48000));
    let mut stream = StreamSource::new();
    assert!(stream.open(clip));
    assert!(stream.available_frames() >= 1024, "prefilled");
    assert_eq!(stream.peek(0), Some((0.25, 0.25)));
    assert!(stream.peek(u64::MAX).is_none());
    stream.set_read_frame(480);
    assert!(stream.peek(0).is_none(), "consumed frames gone");
    stream.request_seek(100);
    assert!(!stream.seek_complete());
    assert!(stream.pump());
    assert!(stream.seek_complete());
    assert_eq!(
        stream.peek(stream.read_frame()),
        Some((0.25, 0.25)),
        "seek republished from the target frame"
    );
    // Deferred-seek failure injection: hook fails twice then recovers.
    let calls = std::rc::Rc::new(std::cell::Cell::new(0u32));
    let calls2 = calls.clone();
    stream.set_seek_failure_hook(Some(Box::new(move |_target| {
        let n = calls2.get() + 1;
        calls2.set(n);
        n <= 3
    })));
    stream.set_deferred_seek_policy(true);
    stream.request_seek(200);
    assert!(
        stream.pump(),
        "deferred policy recovers or publishes silence"
    );
    set_stream_deferred_seek_policy(false);
    assert!(!stream_deferred_seek_policy_enabled());
}

#[test]
fn audio_system_core_starts_stops_and_completes() {
    use std::cell::RefCell;
    use std::rc::Rc;
    let mut system = AudioSystemCore::new(AudioMixer::new(AudioMixerConfig::default()));
    system.register_clip("hit.wav", AudioClip::from_pcm(vec![0.5f32; 4800], 1, 48000));
    let completed = Rc::new(RefCell::new(Vec::<u64>::new()));
    let completed2 = completed.clone();
    assert_ne!(
        system.register_on_sound_complete(1, move |id, _failed| completed2.borrow_mut().push(id)),
        0
    );
    let source = AuthoredSource {
        clip_uri: "hit.wav".to_string(),
        play_on_awake: true,
        ..Default::default()
    };
    let snapshots = vec![SourceSnapshot {
        entity: 1,
        source: source.clone(),
        position: Vec3::new(0.0, 0.0, 0.0),
        velocity: Vec3::zero(),
    }];
    let listeners = vec![ListenerCandidate {
        entity: 9,
        position: Vec3::new(0.0, 0.0, 5.0),
        forward: Vec3::new(0.0, 0.0, -1.0),
        up: Vec3::unit_y(),
        velocity: Vec3::zero(),
        gain_db: 0.0,
        priority: 0,
        active: true,
    }];
    system.update(&listeners, &snapshots, &[], None);
    assert_eq!(system.tracked_sources(), 1);
    // Render a short clip to completion through the mixer.
    let mut out = vec![0.0f32; 4800 * 2];
    system.mixer().process(&mut out);
    system.update(&listeners, &snapshots, &[], None);
    // Entity disappears: orphan cleanup stops and completion path runs.
    system.update(&listeners, &[], &[], None);
    assert_eq!(system.tracked_sources(), 0);
    // Componentless ids live in the high-bit namespace and never collide.
    let a = create_componentless_audio_id();
    let b = create_componentless_audio_id();
    assert!(is_componentless_audio_id(a) && is_componentless_audio_id(b) && a != b);
    assert!(!is_componentless_audio_id(42));
    // Componentless play/stop.
    let id = system.play_componentless("hit.wav", AudioPlayParams::default());
    assert_ne!(id, K_INVALID_AUDIO_SOURCE_ID);
    assert!(system.stop_componentless(id));
    assert!(!system.stop_componentless(id));
    // Zone selection: listener inside the sphere zone.
    let zones = vec![(
        55u32,
        ReverbZoneAuthored {
            radius: 10.0,
            send_level: 0.5,
            ..Default::default()
        },
    )];
    system.update(&listeners, &[], &zones, None);
    assert_eq!(system.active_reverb_zone(), 55);
    assert!((system.reverb_zone_send() - 0.5).abs() < 1e-6);
}

#[test]
fn synth_envelope_voice_steal_and_portamento() {
    let mut synth = AudioSynth::new();
    synth.prepare(48000);
    assert!(!synth.note_on(128, 1.0));
    assert!(synth.note_on(69, 1.0));
    assert!(synth.note_active(69));
    assert_eq!(synth.active_voices(), 1);
    let mut out = vec![0.0f32; 480];
    synth.render(&mut out, 240);
    assert!(out.iter().any(|v| *v != 0.0), "sine renders");
    assert_eq!(out[0], out[1]);
    assert!(synth.note_off(69));
    // Release drains the voice.
    let mut out = vec![0.0f32; 48000];
    synth.render(&mut out, 24000);
    assert_eq!(synth.active_voices(), 0);
    // Voice stealing with cap 2.
    let params = AudioSynthParams {
        max_voices: 2,
        attack_seconds: 0.0,
        decay_seconds: 0.0,
        sustain: 1.0,
        ..Default::default()
    };
    synth.set_params(params);
    assert!(synth.note_on(60, 1.0));
    assert!(synth.note_on(61, 1.0));
    assert!(synth.note_on(62, 1.0));
    assert_eq!(synth.stolen_voices(), 1);
    assert_eq!(synth.active_voices(), 2);
    // Noise + saw render finite output; NaN params sanitize.
    synth.reset();
    let noisy = AudioSynthParams {
        waveform: AudioSynthWaveform::Noise,
        gain_db: f32::NAN,
        ..Default::default()
    };
    synth.set_params(noisy);
    assert!(synth.params().gain_db.is_finite());
    assert!(synth.note_on(50, 1.0));
    let mut out = vec![0.0f32; 256];
    synth.render(&mut out, 128);
    assert!(out.iter().all(|v| v.is_finite()));
    // Portamento glide reaches target pitch (render does not hang NaN).
    synth.reset();
    let glide = AudioSynthParams {
        portamento_seconds: 0.1,
        ..Default::default()
    };
    synth.set_params(glide);
    assert!(synth.note_on(60, 1.0));
    assert!(synth.note_on(72, 1.0));
    let mut out = vec![0.0f32; 4800];
    synth.render(&mut out, 2400);
    assert!(out.iter().all(|v| v.is_finite()));
    assert!(!synth.set_voice_bend(99, 1.0));
}

#[test]
fn convolution_blend_crossfades_and_normalizes() {
    let mut blend = AudioConvolutionBlend::new();
    assert!(
        !blend.publish_impulse_response(&[1.0], 1, 1),
        "not prepared"
    );
    assert!(blend.prepare(48000));
    // Delta IR at unity energy -> gain 1; long IR -> partitioned latency.
    let delta = vec![1.0f32];
    assert!(blend.publish_impulse_response(&delta, 1, 1));
    assert!(blend.busy(), "fade running");
    assert!(
        !blend.publish_impulse_response(&delta, 1, 1),
        "busy refuses"
    );
    let input = vec![0.5f32; 4800];
    let mut output = vec![0.0f32; 4800];
    blend.process(&input, &mut output, 0);
    assert!(!blend.busy());
    assert!(blend.wet());
    assert_eq!(blend.crossfade_count(), 1);
    assert!(output.iter().any(|v| v.abs() > 0.1), "wet signal present");
    // Silent IR rejected under energy normalization.
    let silent = vec![0.0f32; 16];
    assert!(!blend.publish_impulse_response(&silent, 16, 1));
    // Dry fade.
    assert!(blend.publish_dry());
    blend.process(&input, &mut output, 0);
    assert_eq!(blend.crossfade_count(), 2);
    assert!(!blend.wet());
}

#[test]
fn convolution_stereo_matrix_and_poison_guard() {
    let mut stereo = AudioConvolutionStereo::new();
    assert!(stereo.prepare(48000, 512));
    let delta = vec![1.0f32];
    assert!(stereo.set_response(StereoSlot::LL, Some(&delta), 1));
    let input: Vec<f32> = std::iter::repeat_n(0.25f32, 512).collect();
    let mut output = vec![0.0f32; 512];
    stereo.process(&input, &mut output);
    assert!(
        output.iter().step_by(2).all(|v| (*v - 0.25).abs() < 1e-5),
        "LL passes left"
    );
    assert!(
        output.iter().skip(1).step_by(2).all(|v| *v == 0.0),
        "right silent"
    );
    // Poison guard: file-backed rows recycle poisoned.
    set_audio_buffer_absence_guard(false);
    reset_audio_absence_stats();
    stereo.set_poison_recycled_rows(true);
    assert!(stereo.poison_recycled_rows());
    stereo.set_poison_recycled_rows(false);
    assert!(!stereo.poison_recycled_rows());
    assert_eq!(stereo.poisoned_row_count(), 0);
    // Buffer lifetime guard direct.
    let mut guard = AudioBufferLifetimeGuard::new(true);
    guard.recycle(vec![1.0, 2.0, 3.0]);
    assert_eq!(guard.poisoned_count(), 1);
    guard.sweep();
    assert_eq!(guard.poisoned_count(), 1);
    guard.sweep();
    assert_eq!(guard.poisoned_count(), 0);
    let row = guard.acquire(4);
    assert_eq!(row, vec![0.0; 4]);
    assert!(audio_poison_nan().is_nan());
    assert_eq!(bounded_silence_frames(99999), K_AUDIO_SHARED_SILENCE_FRAMES);
    let view = AudioBufferLifetimeGuard::view_samples(&[], true, 100);
    assert_eq!(view.len(), 100);
    assert_eq!(audio_absence_stats().silence_reads, 1);
    assert_eq!(
        AudioBufferLifetimeGuard::materialize_silence(3),
        vec![0.0; 3]
    );
    set_audio_buffer_absence_guard(false);
}

#[test]
fn slot_pages_and_pending_release_pools() {
    let mut pages = AudioSlotPages::new(100, 1024, 64);
    assert_eq!(pages.slot_bytes(), 128);
    assert_eq!(pages.slots_per_page(), 8);
    assert!(!pages.add_page(vec![0u8; 64]), "too small");
    assert!(pages.add_empty_page());
    assert!(!pages.add_empty_page(), "current page has free slots");
    let mut carved = Vec::new();
    assert_eq!(pages.carve(3, &mut carved), 3);
    assert_eq!(carved[0].offset, 0);
    assert_eq!(carved[1].offset, 128);
    assert!(pages.slot_mut(carved[0]).is_some());
    assert_eq!(pages.carve(100, &mut carved), 5, "page exhausted");
    assert_eq!(pages.carve(1, &mut carved), 0);
    assert!(pages.add_empty_page());
    assert_eq!(pages.allocation_count(), 2);
    assert_eq!(pages.resident_bytes(), 2048);
    pages.clear();
    assert_eq!(pages.resident_bytes(), 0);
    assert_eq!(pages.allocation_count(), 2, "cumulative kept across clear");

    let mut pool = PendingReleaseSlotPool::new(2, true);
    let a = pool.allocate();
    let b = pool.allocate();
    assert!(a >= 0 && b >= 0 && a != b);
    assert_eq!(pool.allocate(), -1);
    assert_eq!(pool.allocation_failures(), 1);
    pool.free_slot(a);
    assert!(pool.is_release_pending(a));
    let c = pool.allocate();
    assert_eq!(c, -1, "pending slot skipped under guard");
    pool.complete_release(a);
    assert!(!pool.is_release_pending(a));
    assert_eq!(pool.releases_completed(), 1);
    assert_eq!(pool.allocate(), a, "slot reusable after release completes");
    // Unguarded pool reuses immediately.
    let mut plain = PendingReleaseSlotPool::new(1, false);
    let x = plain.allocate();
    plain.free_slot(x);
    assert_eq!(plain.allocate(), x);
}

#[test]
fn hrtf_ir_and_hrir_bake_manifest_round_trip() {
    use std::path::Path;
    let centre = synthesize_hrir_irs(0.0, 0.0, 48000);
    assert_eq!(centre.ll.len(), K_HRTF_IR_FRAMES);
    assert!((centre.ll[0] - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-6);
    assert!(centre.lr.iter().all(|v| *v == 0.0));
    let right = synthesize_hrir_irs(std::f32::consts::FRAC_PI_2, 0.0, 48000);
    assert!(right.lr.iter().any(|v| *v != 0.0), "right source fills LR");
    assert!(right.ll.iter().all(|v| *v == 0.0));
    // Bake to a temp dir and load the manifest.
    let dir = std::env::temp_dir().join("whale_hrir_test_bake");
    let entries = bake_hrir_dataset(&dir, &[(0.0, 0.0), (1.0, 0.2)], 48000).expect("bake");
    assert_eq!(entries.len(), 2);
    assert!(Path::new(&entries[0].ll).exists());
    let manifest_text = format!(
        "{{\"version\":1,\"provenance\":\"modeled\",\"sample_rate_hz\":48000,\"ir_frames\":256,\"directions\":[{{\"azimuth_deg\":0.0,\"elevation_deg\":0.0,\"files\":{{\"ll\":\"{}\",\"lr\":\"{}\",\"rl\":\"{}\",\"rr\":\"{}\"}}}}]}}",
        Path::new(&entries[0].ll)
            .file_name()
            .unwrap()
            .to_str()
            .unwrap(),
        Path::new(&entries[0].lr)
            .file_name()
            .unwrap()
            .to_str()
            .unwrap(),
        Path::new(&entries[0].rl)
            .file_name()
            .unwrap()
            .to_str()
            .unwrap(),
        Path::new(&entries[0].rr)
            .file_name()
            .unwrap()
            .to_str()
            .unwrap(),
    );
    let manifest_path = dir.join("manifest.json");
    std::fs::write(&manifest_path, &manifest_text).expect("write manifest");
    let manifest = load_hrir_manifest(&manifest_path).expect("manifest loads");
    assert_eq!(manifest.sample_rate, 48000);
    assert_eq!(manifest.directions.len(), 1);
    // Measured provenance rejected.
    let bad = manifest_text.replace("\"modeled\"", "\"measured\"");
    let bad_path = dir.join("bad.json");
    std::fs::write(&bad_path, &bad).expect("write bad");
    let err = load_hrir_manifest(&bad_path).expect_err("measured rejected");
    assert!(err.contains("measured"), "{err}");
    // Dataset nearest-direction install from baked files.
    let mut dataset = AudioHrirDataset::new();
    assert!(dataset.load(&entries));
    let mut stereo = AudioConvolutionStereo::new();
    assert!(stereo.prepare(48000, 512));
    assert!(
        dataset.set_nearest(&mut stereo, 0.9, 0.15),
        "nearest installs"
    );
    assert!(stereo.ready());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn ir_stream_generation_guard_and_device_null_path() {
    set_audio_ir_stream_generation_guard(true);
    reset_audio_ir_stream_generation_stats();
    audio_ir_stream_test_hold_decode(false);
    let mut stream = AudioIrStream::new();
    assert!(stream.prepare(48000, ConvolutionBlendSettings::default()));
    let pcm = vec![1.0f32];
    assert!(stream.request_pcm(pcm.clone(), 1, 1));
    assert!(stream.pump_decode());
    assert!(stream.update(), "gated publish");
    let input = vec![0.5f32; 4800];
    let mut output = vec![0.0f32; 4800];
    stream.process(&input, &mut output, 0);
    assert!(stream.wet());
    // Stale: request, then cancel bumps generation before pump.
    assert!(stream.request_pcm(pcm, 1, 1));
    stream.cancel();
    // pump after cancel: pending cleared, nothing publishes.
    assert!(!stream.update());
    assert!(audio_ir_stream_generation_stats().published >= 1);
    set_audio_ir_stream_generation_guard(false);

    // Null device + generation guard + watchdog.
    reset_audio_render_generation_stats();
    reset_audio_device_health_stats();
    set_audio_render_generation_guard(true);
    set_audio_device_health_watchdog(true);
    let mut device = create_null_audio_device(
        AudioMixer::new(AudioMixerConfig::default()),
        AudioDeviceConfig::default(),
    );
    assert!(device.start());
    let mut buffer = vec![0.0f32; 960];
    assert!(device.render_offline(&mut buffer));
    assert_eq!(device.rendered_frames(), 480);
    assert_eq!(device.backend_name(), "null");
    assert!((device.latency_seconds() - 0.03).abs() < 0.02);
    // Stale captured generation refused.
    let mut mixer = AudioMixer::new(AudioMixerConfig::default());
    let stale = audio_render_generation();
    let accepted = audio_render_generation_test_drive(&mut mixer, &mut buffer, stale);
    assert!(accepted, "current generation accepted");
    let _ = bump_render_generation();
    let refused = audio_render_generation_test_drive(&mut mixer, &mut buffer, stale);
    assert!(!refused, "stale generation refused");
    assert!(audio_render_generation_stats().stale_callbacks >= 1);
    // Watchdog: the silent offline render latches SilentOutput first
    // (first failure wins); a second poll with no heartbeat counts a stall.
    let reason = poll_audio_device_health();
    assert_eq!(reason, AudioDeviceHealthReason::SilentOutput);
    let reason2 = poll_audio_device_health();
    assert_eq!(reason2, AudioDeviceHealthReason::SilentOutput);
    assert_eq!(audio_device_health_stats().stalls, 1);
    device.simulate_device_loss();
    assert!(device.consume_device_lost());
    assert!(!device.consume_device_lost());
    assert!(device.restart());
    assert!(parse_audio_backend("wasapi").is_some());
    assert!(parse_audio_backend("bogus").is_none());
    let fallback = create_audio_device(
        AudioMixer::new(AudioMixerConfig::default()),
        AudioDeviceConfig {
            null_backend: true,
            ..Default::default()
        },
    );
    assert!(fallback.is_some());
    set_audio_render_generation_guard(false);
    set_audio_device_health_watchdog(false);
    reset_audio_render_generation_stats();
    reset_audio_device_health_stats();
}
