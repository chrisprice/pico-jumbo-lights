//! PIO-driven WS2812 LED controller for Raspberry Pi Pico 2 (RP2350A)
//!
//! Drives 12 LED strips using all available PIO state machines:
//! - Pins 0-7: RGB strips (8 strips)
//! - Pins 8-15: RGBW strips (4 data streams mirrored to adjacent pins)
//!   - Pins 8&9: same data, Pins 10&11: same data
//!   - Pins 12&13: same data, Pins 14&15: same data
//!
//! Each strip has 64 LEDs with generative patterns.

#![no_std]
#![no_main]

use defmt::*;
use embassy_executor::Spawner;
use embassy_rp::bind_interrupts;
use embassy_rp::gpio::Level;
use embassy_rp::peripherals::{PIO0, PIO1, PIO2};
use embassy_rp::pio::{
    Config, FifoJoin, Instance, InterruptHandler, Pio, ShiftConfig, ShiftDirection, StateMachine,
};
use embassy_rp::pio_programs::ws2812::{Grb, PioWs2812, PioWs2812Program};
use embassy_rp::Peri;
use embassy_time::{Duration, Ticker, Timer};
use fixed::types::U24F8;
use rand::rngs::SmallRng;
use rand::{Rng, SeedableRng};
use smart_leds::RGB8;
use {defmt_rtt as _, panic_probe as _};

// ============================================================================
// Configuration Constants
// ============================================================================

/// Number of LEDs per strip
const NUM_LEDS: usize = 64;

/// Number of rainbow cycling LEDs per strip (randomly positioned)
const NUM_RAINBOW_LEDS: usize = 8;

/// Frame rate in milliseconds
const FRAME_MS: u64 = 20;

/// Global brightness (0-255). Adjust this to control overall brightness.
const GLOBAL_BRIGHTNESS: u8 = 2;

// ============================================================================
// Color Order Configuration
// ============================================================================

/// RGB color order for RGB strips. Change this to match your strips.
/// Common options: Grb (most WS2812B), Rgb
#[derive(Clone, Copy)]
pub enum RgbOrder {
    Grb,
    Rgb,
    Brg,
    Rbg,
    Gbr,
    Bgr,
}

/// RGBW color order for RGBW strips. Change this to match your strips.
/// Common options: Grbw (most SK6812), Rgbw
#[derive(Clone, Copy)]
pub enum RgbwOrder {
    Grbw,
    Rgbw,
    Wrgb,
    Wgrb,
}

/// Current RGB strip color order - MODIFY THIS TO MATCH YOUR STRIPS
const RGB_ORDER: RgbOrder = RgbOrder::Grb;

/// Current RGBW strip color order - MODIFY THIS TO MATCH YOUR STRIPS
const RGBW_ORDER: RgbwOrder = RgbwOrder::Grbw;

impl RgbOrder {
    /// Get channel names in order for test sequence display
    fn channel_names(self) -> [&'static str; 3] {
        match self {
            RgbOrder::Grb => ["Green", "Red", "Blue"],
            RgbOrder::Rgb => ["Red", "Green", "Blue"],
            RgbOrder::Brg => ["Blue", "Red", "Green"],
            RgbOrder::Rbg => ["Red", "Blue", "Green"],
            RgbOrder::Gbr => ["Green", "Blue", "Red"],
            RgbOrder::Bgr => ["Blue", "Green", "Red"],
        }
    }
}

impl RgbwOrder {
    /// Pack RGBW into u32 according to color order (MSB first for PIO)
    fn pack(self, r: u8, g: u8, b: u8, w: u8) -> u32 {
        match self {
            RgbwOrder::Grbw => ((g as u32) << 24) | ((r as u32) << 16) | ((b as u32) << 8) | (w as u32),
            RgbwOrder::Rgbw => ((r as u32) << 24) | ((g as u32) << 16) | ((b as u32) << 8) | (w as u32),
            RgbwOrder::Wrgb => ((w as u32) << 24) | ((r as u32) << 16) | ((g as u32) << 8) | (b as u32),
            RgbwOrder::Wgrb => ((w as u32) << 24) | ((g as u32) << 16) | ((r as u32) << 8) | (b as u32),
        }
    }

    /// Get channel names in order for test sequence display
    fn channel_names(self) -> [&'static str; 4] {
        match self {
            RgbwOrder::Grbw => ["Green", "Red", "Blue", "White"],
            RgbwOrder::Rgbw => ["Red", "Green", "Blue", "White"],
            RgbwOrder::Wrgb => ["White", "Red", "Green", "Blue"],
            RgbwOrder::Wgrb => ["White", "Green", "Red", "Blue"],
        }
    }
}

// ============================================================================
// Brightness Control
// ============================================================================

/// Apply global brightness to a color value
fn apply_brightness(value: u8, brightness: u8) -> u8 {
    ((value as u16 * brightness as u16) / 255) as u8
}

/// Apply brightness to RGB
fn rgb_with_brightness(r: u8, g: u8, b: u8) -> (u8, u8, u8) {
    (
        apply_brightness(r, GLOBAL_BRIGHTNESS),
        apply_brightness(g, GLOBAL_BRIGHTNESS),
        apply_brightness(b, GLOBAL_BRIGHTNESS),
    )
}

/// Apply brightness to RGBW
fn rgbw_with_brightness(r: u8, g: u8, b: u8, w: u8) -> (u8, u8, u8, u8) {
    (
        apply_brightness(r, GLOBAL_BRIGHTNESS),
        apply_brightness(g, GLOBAL_BRIGHTNESS),
        apply_brightness(b, GLOBAL_BRIGHTNESS),
        apply_brightness(w, GLOBAL_BRIGHTNESS),
    )
}

// ============================================================================
// Color Generation
// ============================================================================

/// Generate a rainbow color from wheel position (0-255)
fn wheel(mut pos: u8) -> (u8, u8, u8) {
    pos = 255 - pos;
    if pos < 85 {
        (255 - pos * 3, 0, pos * 3)
    } else if pos < 170 {
        let pos = pos - 85;
        (0, pos * 3, 255 - pos * 3)
    } else {
        let pos = pos - 170;
        (pos * 3, 255 - pos * 3, 0)
    }
}

/// Background colors for each strip (distinct hues)
const BACKGROUND_COLORS: [(u8, u8, u8); 12] = [
    (20, 0, 0),    // Strip 0: Dark red
    (20, 10, 0),   // Strip 1: Dark orange
    (20, 20, 0),   // Strip 2: Dark yellow
    (0, 20, 0),    // Strip 3: Dark green
    (0, 20, 10),   // Strip 4: Dark teal
    (0, 20, 20),   // Strip 5: Dark cyan
    (0, 0, 20),    // Strip 6: Dark blue
    (10, 0, 20),   // Strip 7: Dark purple
    (20, 0, 20),   // Strip 8: Dark magenta (RGBW)
    (20, 0, 10),   // Strip 9: Dark pink (RGBW)
    (10, 10, 10),  // Strip 10: Dark gray (RGBW)
    (5, 10, 15),   // Strip 11: Dark slate (RGBW)
];

// ============================================================================
// Pattern State
// ============================================================================

/// Pattern mode for each strip
#[derive(Clone, Copy, PartialEq)]
enum PatternMode {
    /// Normal generative pattern (background + rainbow LEDs)
    Normal,
    /// Test pattern for color order calibration
    Test,
    /// Counting pattern to determine number of LEDs
    Counting,
}

/// State for a single strip's pattern
struct StripPattern {
    /// Indices of LEDs that show rainbow cycling
    rainbow_positions: [usize; NUM_RAINBOW_LEDS],
    /// Background color (r, g, b)
    background: (u8, u8, u8),
    /// Pattern mode
    mode: PatternMode,
}

impl StripPattern {
    fn new(strip_index: usize, rng: &mut SmallRng, mode: PatternMode) -> Self {
        let mut rainbow_positions = [0usize; NUM_RAINBOW_LEDS];
        for i in 0..NUM_RAINBOW_LEDS {
            loop {
                let pos = rng.gen_range(0..NUM_LEDS);
                let mut duplicate = false;
                for j in 0..i {
                    if rainbow_positions[j] == pos {
                        duplicate = true;
                        break;
                    }
                }
                if !duplicate {
                    rainbow_positions[i] = pos;
                    break;
                }
            }
        }

        Self {
            rainbow_positions,
            background: BACKGROUND_COLORS[strip_index % BACKGROUND_COLORS.len()],
            mode,
        }
    }

    /// Generate RGB data for this strip at the given frame
    fn generate_rgb(&self, frame: u32, buffer: &mut [RGB8; NUM_LEDS]) {
        match self.mode {
            PatternMode::Normal => self.generate_rgb_normal(frame, buffer),
            PatternMode::Test => self.generate_rgb_test(frame, buffer),
            PatternMode::Counting => self.generate_rgb_counting(buffer),
        }
    }

    fn generate_rgb_normal(&self, frame: u32, buffer: &mut [RGB8; NUM_LEDS]) {
        let (bg_r, bg_g, bg_b) = rgb_with_brightness(
            self.background.0,
            self.background.1,
            self.background.2,
        );

        for i in 0..NUM_LEDS {
            let mut is_rainbow = false;
            for &pos in &self.rainbow_positions {
                if pos == i {
                    is_rainbow = true;
                    break;
                }
            }

            let (r, g, b) = if is_rainbow {
                let phase = ((i as u32 * 17 + frame) % 256) as u8;
                let (wr, wg, wb) = wheel(phase);
                rgb_with_brightness(wr, wg, wb)
            } else {
                (bg_r, bg_g, bg_b)
            };

            buffer[i] = RGB8::new(r, g, b);
        }
    }

    fn generate_rgb_test(&self, frame: u32, buffer: &mut [RGB8; NUM_LEDS]) {
        let cycle = (frame / 100) % 4;
        let section_size = NUM_LEDS / 3;

        for i in 0..NUM_LEDS {
            let (r, g, b) = match cycle {
                0 => {
                    if i < section_size {
                        (255, 0, 0)
                    } else if i < section_size * 2 {
                        (0, 255, 0)
                    } else {
                        (0, 0, 255)
                    }
                }
                1 => (255, 0, 0),
                2 => (0, 255, 0),
                3 => (0, 0, 255),
                _ => (0, 0, 0),
            };

            let (r, g, b) = rgb_with_brightness(r, g, b);
            buffer[i] = RGB8::new(r, g, b);
        }
    }

    /// Generate RGBW data for this strip at the given frame
    fn generate_rgbw(&self, frame: u32, buffer: &mut [u32; NUM_LEDS]) {
        match self.mode {
            PatternMode::Normal => self.generate_rgbw_normal(frame, buffer),
            PatternMode::Test => self.generate_rgbw_test(frame, buffer),
            PatternMode::Counting => self.generate_rgbw_counting(buffer),
        }
    }

    fn generate_rgbw_normal(&self, frame: u32, buffer: &mut [u32; NUM_LEDS]) {
        let (bg_r, bg_g, bg_b, bg_w) = rgbw_with_brightness(
            self.background.0,
            self.background.1,
            self.background.2,
            0,
        );

        for i in 0..NUM_LEDS {
            let mut is_rainbow = false;
            for &pos in &self.rainbow_positions {
                if pos == i {
                    is_rainbow = true;
                    break;
                }
            }

            let (r, g, b, w) = if is_rainbow {
                let phase = ((i as u32 * 17 + frame) % 256) as u8;
                let (wr, wg, wb) = wheel(phase);
                rgbw_with_brightness(wr, wg, wb, 0)
            } else {
                (bg_r, bg_g, bg_b, bg_w)
            };

            buffer[i] = RGBW_ORDER.pack(r, g, b, w);
        }
    }

    fn generate_rgbw_test(&self, frame: u32, buffer: &mut [u32; NUM_LEDS]) {
        let cycle = (frame / 100) % 5;
        let section_size = NUM_LEDS / 4;

        for i in 0..NUM_LEDS {
            let (r, g, b, w) = match cycle {
                0 => {
                    if i < section_size {
                        (255, 0, 0, 0)
                    } else if i < section_size * 2 {
                        (0, 255, 0, 0)
                    } else if i < section_size * 3 {
                        (0, 0, 255, 0)
                    } else {
                        (0, 0, 0, 255)
                    }
                }
                1 => (255, 0, 0, 0),
                2 => (0, 255, 0, 0),
                3 => (0, 0, 255, 0),
                4 => (0, 0, 0, 255),
                _ => (0, 0, 0, 0),
            };

            let (r, g, b, w) = rgbw_with_brightness(r, g, b, w);
            buffer[i] = RGBW_ORDER.pack(r, g, b, w);
        }
    }

    /// Generate RGB counting pattern - groups of 10 LEDs in alternating colors
    /// Colors cycle: Red(1-10), Green(11-20), Blue(21-30), Yellow(31-40), Cyan(41-50), Magenta(51-60), White(61-70)...
    fn generate_rgb_counting(&self, buffer: &mut [RGB8; NUM_LEDS]) {
        const COUNTING_COLORS: [(u8, u8, u8); 7] = [
            (255, 0, 0),     // Red: 1-10
            (0, 255, 0),     // Green: 11-20
            (0, 0, 255),     // Blue: 21-30
            (255, 255, 0),   // Yellow: 31-40
            (0, 255, 255),   // Cyan: 41-50
            (255, 0, 255),   // Magenta: 51-60
            (255, 255, 255), // White: 61-70
        ];

        for i in 0..NUM_LEDS {
            let group = i / 10;
            let color_idx = group % COUNTING_COLORS.len();
            let (r, g, b) = COUNTING_COLORS[color_idx];
            let (r, g, b) = rgb_with_brightness(r, g, b);
            buffer[i] = RGB8::new(r, g, b);
        }
    }

    /// Generate RGBW counting pattern - groups of 10 LEDs in alternating colors
    fn generate_rgbw_counting(&self, buffer: &mut [u32; NUM_LEDS]) {
        const COUNTING_COLORS: [(u8, u8, u8, u8); 7] = [
            (255, 0, 0, 0),     // Red: 1-10
            (0, 255, 0, 0),     // Green: 11-20
            (0, 0, 255, 0),     // Blue: 21-30
            (255, 255, 0, 0),   // Yellow: 31-40
            (0, 255, 255, 0),   // Cyan: 41-50
            (255, 0, 255, 0),   // Magenta: 51-60
            (0, 0, 0, 255),     // White (W channel): 61-70
        ];

        for i in 0..NUM_LEDS {
            let group = i / 10;
            let color_idx = group % COUNTING_COLORS.len();
            let (r, g, b, w) = COUNTING_COLORS[color_idx];
            let (r, g, b, w) = rgbw_with_brightness(r, g, b, w);
            buffer[i] = RGBW_ORDER.pack(r, g, b, w);
        }
    }
}

// ============================================================================
// Custom RGBW driver with mirror pin support
// ============================================================================

/// RGBW WS2812 driver with hardware mirroring support
pub struct Ws2812RgbwMirror<'d, P: Instance, const S: usize> {
    dma: Peri<'d, embassy_rp::dma::AnyChannel>,
    sm: StateMachine<'d, P, S>,
}

impl<'d, P: Instance, const S: usize> Ws2812RgbwMirror<'d, P, S> {
    /// Create a new RGBW driver that outputs to two consecutive pins simultaneously
    ///
    /// Both pins receive the same data, allowing hardware mirroring.
    /// The pins MUST be consecutive (e.g., pin 8 and pin 9).
    pub fn new(
        pio: &mut embassy_rp::pio::Common<'d, P>,
        mut sm: StateMachine<'d, P, S>,
        dma: Peri<'d, impl embassy_rp::dma::Channel>,
        pin: Peri<'d, impl embassy_rp::pio::PioPin>,
        mirror_pin: Peri<'d, impl embassy_rp::pio::PioPin>,
    ) -> Self {
        // Build the PIO program using pio crate
        // Use 2-bit side-set to drive both pins simultaneously
        let side_set = pio::SideSet::new(false, 2, false);
        let mut a: pio::Assembler<32> = pio::Assembler::new_with_side_set(side_set);

        let mut wrap_target = a.label();
        let mut wrap_source = a.label();
        let mut do_zero = a.label();

        // Set both pins as outputs (PINDIRS = 0b11 = 3)
        a.set_with_side_set(pio::SetDestination::PINDIRS, 3, 0);
        a.bind(&mut wrap_target);
        // T3 cycles: output bit, side low (both pins low = 0b00 = 0)
        a.out_with_delay_and_side_set(pio::OutDestination::X, 1, 2, 0);
        // T1 cycles: if bit is 0, jump to do_zero, side high (both pins high = 0b11 = 3)
        a.jmp_with_delay_and_side_set(pio::JmpCondition::XIsZero, &mut do_zero, 1, 3);
        // T2 cycles: bit is 1, stay high (both pins high = 0b11 = 3)
        a.jmp_with_delay_and_side_set(pio::JmpCondition::Always, &mut wrap_target, 4, 3);
        a.bind(&mut do_zero);
        // T2 cycles: bit is 0, go low (both pins low = 0b00 = 0)
        a.nop_with_delay_and_side_set(4, 0);
        a.bind(&mut wrap_source);

        let prg = a.assemble_with_wrap(wrap_source, wrap_target);
        let prg = pio.load_program(&prg);

        let out_pin = pio.make_pio_pin(pin);
        let mirror = pio.make_pio_pin(mirror_pin);

        let mut cfg = Config::default();
        cfg.set_out_pins(&[&out_pin]);
        cfg.set_set_pins(&[&out_pin, &mirror]);
        // Side-set controls both pins (must be consecutive)
        cfg.use_program(&prg, &[&out_pin, &mirror]);

        // Clock config for 800kHz WS2812
        let clock_freq = U24F8::from_num(embassy_rp::clocks::clk_sys_freq() / 1000);
        let ws2812_freq = U24F8::from_num(800);
        let cycles_per_bit = U24F8::from_num(10); // T1+T2+T3 = 2+5+3 = 10
        let bit_freq = ws2812_freq * cycles_per_bit;
        cfg.clock_divider = clock_freq / bit_freq;

        cfg.fifo_join = FifoJoin::TxOnly;
        cfg.shift_out = ShiftConfig {
            auto_fill: true,
            threshold: 32, // 32 bits for RGBW
            direction: ShiftDirection::Left,
        };

        sm.set_config(&cfg);

        // Configure both pins as outputs
        sm.set_pin_dirs(embassy_rp::pio::Direction::Out, &[&out_pin, &mirror]);
        sm.set_pins(Level::Low, &[&out_pin, &mirror]);
        sm.set_enable(true);

        Self {
            dma: dma.into(),
            sm,
        }
    }

    /// Write RGBW data to the strip (and its mirror)
    pub async fn write(&mut self, data: &[u32; NUM_LEDS]) {
        self.sm.tx().dma_push(self.dma.reborrow(), data, false).await;
        Timer::after_micros(55).await;
    }
}

// ============================================================================
// Interrupt Handlers
// ============================================================================

bind_interrupts!(struct Irqs0 {
    PIO0_IRQ_0 => InterruptHandler<PIO0>;
});

bind_interrupts!(struct Irqs1 {
    PIO1_IRQ_0 => InterruptHandler<PIO1>;
});

bind_interrupts!(struct Irqs2 {
    PIO2_IRQ_0 => InterruptHandler<PIO2>;
});

// ============================================================================
// Main Entry Point
// ============================================================================

#[embassy_executor::main]
async fn main(_spawner: Spawner) -> ! {
    info!("Starting PIO LED controller");
    info!("RGB strips: pins 0-7, RGBW strips: pins 8-15 (adjacent pairs mirrored)");
    info!("RGB color order: {:?}", RGB_ORDER.channel_names());
    info!("RGBW color order: {:?}", RGBW_ORDER.channel_names());
    info!("");
    info!("=== RGB Test Pattern (Pin 0) ===");
    info!("Cycles every 2 seconds:");
    info!("  1. Strip divided into 3 sections: R | G | B");
    info!("  2. All Red");
    info!("  3. All Green");
    info!("  4. All Blue");
    info!("If colors appear wrong, adjust RGB_ORDER constant.");
    info!("");
    info!("=== RGB Counting Pattern (Pin 1) ===");
    info!("Groups of 10 LEDs in different colors:");
    info!("  1-10: Red, 11-20: Green, 21-30: Blue");
    info!("  31-40: Yellow, 41-50: Cyan, 51-60: Magenta, 61-70: White");
    info!("Count the lit LEDs to determine actual strip length.");
    info!("");
    info!("=== RGBW Test Pattern (Pins 8&9) ===");
    info!("Cycles every 2 seconds:");
    info!("  1. Strip divided into 4 sections: R | G | B | W");
    info!("  2. All Red");
    info!("  3. All Green");
    info!("  4. All Blue");
    info!("  5. All White");
    info!("If colors appear wrong, adjust RGBW_ORDER constant.");
    info!("");
    info!("=== RGBW Counting Pattern (Pins 10&11) ===");
    info!("Groups of 10 LEDs in different colors:");
    info!("  1-10: Red, 11-20: Green, 21-30: Blue");
    info!("  31-40: Yellow, 41-50: Cyan, 51-60: Magenta, 61-70: White (W)");

    let p = embassy_rp::init(Default::default());

    let mut rng = SmallRng::seed_from_u64(0x12345678);

    // Initialize patterns for all 12 strips
    // Pin 0: RGB Test, Pin 1: RGB Counting, Pins 2-7: Normal
    // Pin 8: RGBW Test, Pin 9: RGBW Counting, Pins 10-11: Normal
    let patterns: [StripPattern; 12] = [
        StripPattern::new(0, &mut rng, PatternMode::Test),
        StripPattern::new(1, &mut rng, PatternMode::Counting),
        StripPattern::new(2, &mut rng, PatternMode::Normal),
        StripPattern::new(3, &mut rng, PatternMode::Normal),
        StripPattern::new(4, &mut rng, PatternMode::Normal),
        StripPattern::new(5, &mut rng, PatternMode::Normal),
        StripPattern::new(6, &mut rng, PatternMode::Normal),
        StripPattern::new(7, &mut rng, PatternMode::Normal),
        StripPattern::new(8, &mut rng, PatternMode::Test),
        StripPattern::new(9, &mut rng, PatternMode::Counting),
        StripPattern::new(10, &mut rng, PatternMode::Normal),
        StripPattern::new(11, &mut rng, PatternMode::Normal),
    ];

    // Initialize PIO0 for pins 0-3 (RGB strips)
    let Pio {
        common: mut common0,
        sm0: sm0_0,
        sm1: sm0_1,
        sm2: sm0_2,
        sm3: sm0_3,
        ..
    } = Pio::new(p.PIO0, Irqs0);

    let program0 = PioWs2812Program::new(&mut common0);
    let mut rgb0 = PioWs2812::<_, _, NUM_LEDS, Grb>::new(&mut common0, sm0_0, p.DMA_CH0, p.PIN_0, &program0);
    let mut rgb1 = PioWs2812::<_, _, NUM_LEDS, Grb>::new(&mut common0, sm0_1, p.DMA_CH1, p.PIN_1, &program0);
    let mut rgb2 = PioWs2812::<_, _, NUM_LEDS, Grb>::new(&mut common0, sm0_2, p.DMA_CH2, p.PIN_2, &program0);
    let mut rgb3 = PioWs2812::<_, _, NUM_LEDS, Grb>::new(&mut common0, sm0_3, p.DMA_CH3, p.PIN_3, &program0);

    // Initialize PIO1 for pins 4-7 (RGB strips)
    let Pio {
        common: mut common1,
        sm0: sm1_0,
        sm1: sm1_1,
        sm2: sm1_2,
        sm3: sm1_3,
        ..
    } = Pio::new(p.PIO1, Irqs1);

    let program1 = PioWs2812Program::new(&mut common1);
    let mut rgb4 = PioWs2812::<_, _, NUM_LEDS, Grb>::new(&mut common1, sm1_0, p.DMA_CH4, p.PIN_4, &program1);
    let mut rgb5 = PioWs2812::<_, _, NUM_LEDS, Grb>::new(&mut common1, sm1_1, p.DMA_CH5, p.PIN_5, &program1);
    let mut rgb6 = PioWs2812::<_, _, NUM_LEDS, Grb>::new(&mut common1, sm1_2, p.DMA_CH6, p.PIN_6, &program1);
    let mut rgb7 = PioWs2812::<_, _, NUM_LEDS, Grb>::new(&mut common1, sm1_3, p.DMA_CH7, p.PIN_7, &program1);

    // Initialize PIO2 for pins 8-15 (RGBW strips with adjacent pin mirroring)
    // Each state machine drives two consecutive pins with the same data
    let Pio {
        common: mut common2,
        sm0: sm2_0,
        sm1: sm2_1,
        sm2: sm2_2,
        sm3: sm2_3,
        ..
    } = Pio::new(p.PIO2, Irqs2);

    let mut rgbw8 = Ws2812RgbwMirror::new(&mut common2, sm2_0, p.DMA_CH8, p.PIN_8, p.PIN_9);
    let mut rgbw9 = Ws2812RgbwMirror::new(&mut common2, sm2_1, p.DMA_CH9, p.PIN_10, p.PIN_11);
    let mut rgbw10 = Ws2812RgbwMirror::new(&mut common2, sm2_2, p.DMA_CH10, p.PIN_12, p.PIN_13);
    let mut rgbw11 = Ws2812RgbwMirror::new(&mut common2, sm2_3, p.DMA_CH11, p.PIN_14, p.PIN_15);

    // LED data buffers
    let mut rgb_buffers: [[RGB8; NUM_LEDS]; 8] = [[RGB8::default(); NUM_LEDS]; 8];
    let mut rgbw_buffers: [[u32; NUM_LEDS]; 4] = [[0; NUM_LEDS]; 4];

    let mut frame: u32 = 0;
    let mut ticker = Ticker::every(Duration::from_millis(FRAME_MS));

    info!("Starting animation loop");

    loop {
        // Generate RGB patterns
        for i in 0..8 {
            patterns[i].generate_rgb(frame, &mut rgb_buffers[i]);
        }
        // Generate RGBW patterns
        for i in 0..4 {
            patterns[i + 8].generate_rgbw(frame, &mut rgbw_buffers[i]);
        }

        // Write to RGB strips
        rgb0.write(&rgb_buffers[0]).await;
        rgb1.write(&rgb_buffers[1]).await;
        rgb2.write(&rgb_buffers[2]).await;
        rgb3.write(&rgb_buffers[3]).await;
        rgb4.write(&rgb_buffers[4]).await;
        rgb5.write(&rgb_buffers[5]).await;
        rgb6.write(&rgb_buffers[6]).await;
        rgb7.write(&rgb_buffers[7]).await;

        // Write to RGBW strips (with hardware mirroring)
        rgbw8.write(&rgbw_buffers[0]).await;
        rgbw9.write(&rgbw_buffers[1]).await;
        rgbw10.write(&rgbw_buffers[2]).await;
        rgbw11.write(&rgbw_buffers[3]).await;

        frame = frame.wrapping_add(1);
        ticker.next().await;
    }
}
