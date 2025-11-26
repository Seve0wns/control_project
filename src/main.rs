#![no_std]
#![no_main]

use defmt_rtt as _;
use panic_probe as _;

//macro essencial para uso do rtic
#[rtic::app(device=stm32f4xx_hal::pac,peripherals=true, dispatchers=[EXTI0])]
mod app {
    use stm32f4xx_hal::{
        ClearFlags, Listen,
        adc::{
            Adc,
            config::{AdcConfig, Clock, Dma, Resolution, SampleTime, Scan, Sequence},
        },
        dma::{
            PeripheralToMemory, Stream0, StreamsTuple, Transfer, config::DmaConfig,
            traits::StreamISR,
        },
        gpio::GpioExt,
        pac::{ADC1, DMA2, TIM1, TIM2},
        rcc::{Config, RccExt},
        timer::{self, Event, PwmChannel, PwmExt, TimerExt},
    };

    //frequência de clock da CPU - 32MHz
    static SYSFREQ: fugit::Hertz<u32> = fugit::Hertz::<u32>::from_raw(32_000_000);
    //frequência de clock dos timers - 2MHz
    static TIMFREQ: fugit::Hertz<u32> = fugit::Hertz::<u32>::from_raw(2_000_000);
    //período do PWM - 160e-6
    static PERIOD: fugit::MicrosDuration<u32> = fugit::MicrosDuration::<u32>::from_ticks(160);
    //frequência do PWM - 6250Hz
    static FREQ: fugit::Hertz<u32> = fugit::Hertz::<u32>::from_raw(6_250);
    //Mudança em milivolts do sinal de referência a cada ciclo do pwm (18_000-6_000)/50, 8ms/160us=50
    static PACE: u16 = 120;

    static MAX_VOLTAGE: u16 = 24_000;
    static VFLOOR: u16 = MAX_VOLTAGE / 4;
    static VCEILING: u16 = 3 * VFLOOR;

    type DMATransfer =
        Transfer<Stream0<DMA2>, 0, Adc<ADC1>, PeripheralToMemory, &'static mut [u16; 1]>;
    type YArray = [u16; 1];

    //struct para controle do PWM
    pub struct PwmController {
        channel: PwmChannel<TIM1, 0>,
    }
    impl PwmController {
        //modifica duty cycle do PWM com base em tensão, recebe voltagem requerida e voltagem máxima(duty cycle 100%) para calcular duty cycle apropriado
        pub fn mod_dc(&mut self, voltage: u16, max_voltage: u16) {
            let max_dc = self.channel.get_max_duty() as u32;
            //calculo do duty cycle, necessário converter pra u32 para que a multiplicação não cause overflow
            let duty: u32 = (voltage as u32) * max_dc / (max_voltage as u32);
            self.channel.set_duty(duty as u16);
            // let percentage = self.channel.get_duty() * 100 / self.channel.get_max_duty();
            // defmt::info!("duty cycle:{}%", percentage);
        }
        //retorna contagem de duty cycle atual
        pub fn get_dc(&mut self) -> u16 {
            self.channel.get_duty()
        }
    }

    //recursos compartilhados entre multiplas threads
    //timer: controle das interrupções no controle do sinal de referência
    //voltage: valor atual de tenção do sinal de referência em milivolts
    //pwm: objeto controlador do PWM
    //transfer: objeto controlador da transferência do DMA
    //y: Vetor de valores medidos de Y para cálculo do controlador
    #[shared]
    struct Shared {
        timer: timer::CounterUs<TIM2>,
        voltage: u16,
        pwm: PwmController,
        transfer: DMATransfer,
        y: YArray,
    }

    //recursos locais não voláteis
    //state: estado da máquina de estados para controle do sinal de referência
    //count: Contador de ticks para avanço da máquina de estados
    #[local]
    struct Local {
        state: u8,
        count: u8,
    }

    #[init]
    fn init(ctx: init::Context) -> (Shared, Local, init::Monotonics) {
        let dp: stm32f4xx_hal::pac::Peripherals = ctx.device;

        //configuração geral de clock
        let mut rcc = dp.RCC.freeze(
            Config::hsi()
                .sysclk(SYSFREQ)
                .pclk1(TIMFREQ)
                .pclk2(TIMFREQ)
                .hclk(SYSFREQ),
        );

        let gpioa = dp.GPIOA.split(&mut rcc);

        //Configuração do timer para controle do sinal de referência, timer 2 com período de 160us
        let mut timer = dp.TIM2.counter_us(&mut rcc);
        timer.start(PERIOD).unwrap();
        timer.listen(Event::Update);

        //Configuração sinal de PWM, frequência de 6250Hz no canal 1, pino PA8
        let (_, (ch1, ..)) = dp.TIM1.pwm_hz(FREQ, &mut rcc);
        let mut ch1 = ch1.with(gpioa.pa8);
        ch1.set_duty(0);
        ch1.enable();
        let pc = PwmController { channel: ch1 };

        //Configuração do ADC com DMA, pino PA0, stream 0 do DMA2 no ADC1
        let adc_pin = gpioa.pa0.into_analog();
        let dma = StreamsTuple::new(dp.DMA2, &mut rcc);
        //config do DMA com interrupção de completude habilitada e buffer duplo desabilitado
        let dma_config = DmaConfig::default()
            .transfer_complete_interrupt(true)
            .double_buffer(false);
        //config do ADC, com uma única leitura de apenas um canal com resolução de 12 bits e clock de 8MHz
        let adc_config = AdcConfig::default()
            .dma(Dma::Single)
            .scan(Scan::Disabled)
            .resolution(Resolution::Twelve)
            .clock(Clock::Pclk2_div_4);
        let mut adc = Adc::new(dp.ADC1, true, adc_config, &mut rcc);
        adc.configure_channel(&adc_pin, Sequence::One, SampleTime::Cycles_28);
        //criação do buffer estático do DMA
        let adc_buffer = cortex_m::singleton!(:[u16;1]=[0;1]).unwrap();
        let mut transfer =
            Transfer::init_peripheral_to_memory(dma.0, adc, adc_buffer, None, dma_config);

        transfer.start(|adc| adc.start_conversion());
        (
            Shared {
                timer,
                voltage: 0_u16,
                pwm: pc,
                transfer,
                y: [0_u16; 1],
            },
            Local {
                state: 4_u8,
                count: 0_u8,
            },
            init::Monotonics(),
        )
    }

    #[idle]
    fn idle(_: idle::Context) -> ! {
        loop {
            cortex_m::asm::wfi();
        }
    }

    //máquina de estados para controle do sinal de referência
    //estado 0: tensão estática em VCEILING
    //estado 1: queda gradual da tensão até VFLOOR
    //estado 2: tensão estática em VFLOOR
    //estado 3: aumento gradual da tensão até VCEILING
    //estado 4: estado inicial com incremento gradual da tensão de 0 até VFLOOR
    //retorna os novos valores de: estado, contador e tensão
    fn state_machine(st: u8, ct: u8, v: u16) -> (u8, u8, u16) {
        if st == 0 && ct == 50 {
            (1, 0, v)
        } else if st == 1 {
            if ct == 100 {
                (2, 0, VFLOOR)
            } else {
                (st, ct + 1, VCEILING.saturating_sub(PACE * (ct as u16 + 1)))
            }
        } else if st == 2 && ct == 50 {
            (3, 0, v)
        } else if st == 3 {
            if ct == 100 {
                (0, 0, VCEILING)
            } else {
                (st, ct + 1, VFLOOR.saturating_add(PACE * (ct as u16 + 1)))
            }
        } else if st == 4 {
            if v >= VFLOOR {
                (2, 0, VFLOOR)
            } else {
                (st, ct + 1, (ct as u16 + 1) * PACE)
            }
        } else {
            (st, ct + 1, v)
        }
    }

    //regulação da tensão lida pelo ADC para reverter condicionamento do sinal
    fn regulate_voltage(voltage: u16) -> u16 {
        if voltage < 500 {
            0
        } else {
            (voltage - 500) * 10
        }
    }

    //tarefa de controle do sinal de referência
    #[task(binds=TIM2,local=[state,count],shared=[timer,voltage,pwm,transfer])]
    fn ref_update(mut ctx: ref_update::Context) {
        ctx.shared.timer.lock(|tim| tim.clear_all_flags());
        let vcopy: u16 = ctx.shared.voltage.lock(|vref| *vref);

        let (state, count, voltage) = state_machine(*ctx.local.state, *ctx.local.count, vcopy);

        ctx.shared.voltage.lock(|v| *v = voltage);
        *ctx.local.state = state;
        *ctx.local.count = count;
        ctx.shared.transfer.lock(|transfer| {
            if transfer.is_transfer_complete() {
                transfer.start(|adc| adc.start_conversion());
            } else {
                defmt::info!("transfer not complete, skipping");
            }
        });
        // ctx.shared.pwm.lock(|pwm| pwm.mod_dc(voltage, MAX_VOLTAGE));
        // defmt::info!("v:{}", voltage);
    }

    //tarefa de controle do DMA, disparada quando a transferência é concluída
    #[task(binds=DMA2_STREAM0,shared=[transfer, y])]
    fn dma(mut ctx: dma::Context) {
        let sample_in_mv = ctx.shared.transfer.lock(|transfer| {
            transfer.peripheral().make_sample_to_millivolts()(
                transfer.peripheral().current_sample(),
            )
        });
        // defmt::info!("mV:{}", sample_in_mv);
        ctx.shared.y.lock(|y| y[0] = regulate_voltage(sample_in_mv));
        //dispara a thread de cálculo do controlador
        controller_calc::spawn().ok();
    }

    //tarefa do controlador digital
    #[task(shared=[pwm,y,voltage])]
    fn controller_calc(mut ctx: controller_calc::Context) {
        let ycopy = ctx.shared.y.lock(|y| *y);
        let vcopy = ctx.shared.voltage.lock(|v| *v);
        ctx.shared.pwm.lock(|pwm| pwm.mod_dc(vcopy, MAX_VOLTAGE));
        defmt::info!("y[k]= {}", ycopy[0]);
    }
}
