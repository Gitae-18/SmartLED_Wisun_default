# Firmware changelog

## 1.0.6 - 2026-11-20

### Changed

- Separated physical sensor acquisition from the AI inference and SNAP
  transmission schedules.
- Kept ultrasonic acquisition on a 100 ms `HAL_GetTick()` cadence using
  4,096 ADC samples and FFT processing.
- Added a 1-second DC monitoring cycle:
  - 500 voltage samples at 5 kHz using TIM6-triggered ADC1 DMA, covering a
    100 ms window.
  - Voltage average, maximum, minimum, peak-to-peak ripple in mV, and
    mean-removed AC ripple RMS in mV.
  - Current averaging over 32 injected ADC conversions.
  - Temperature averaging over 8 ADC2 conversions.
  - Output-power calculation from average voltage and current.
- Added one CSV record per completed DC cycle with the following fields:

  ```text
  Timestamp(ms),V_avg(V),V_max(V),V_min(V),V_ripple(mV),V_rms(mV),I_avg(A),P_out(W),T_c(C),Frequency(kHz),Amplitude(ADC peak count)
  ```

- SNAP and AI processing now reuse the latest valid DC measurement while
  retaining their independently configured schedules.
- Added ADC DMA ownership tracking so ultrasonic and DC voltage captures do
  not run concurrently.
- Added CSV logger mode, suppressing standard debug, timing, packet-dump,
  `printf`, and UART echo output on the logging port.

### Timing behavior

- ADC1, TIM6, and DMA are shared by the ultrasonic and DC voltage paths.
  During the once-per-second 100 ms DC voltage burst, one pending ultrasonic
  request is coalesced. This produces an ultrasonic gap of approximately
  200 ms once per second.
- SNAP requests are retained while the DC burst is active and are serviced
  after the next ultrasonic frame. They are delayed by approximately
  100-110 ms rather than dropped.

### Validation

- STM32 firmware compilation and linking completed successfully.
- HI/RUL and light-event regression tests passed.
- Board-level validation is still required for the exact 5 kHz trigger
  interval, the 500-sample DMA completion time, ADC channel restoration, and
  uninterrupted CSV output.

## 1.0.5

- Previous application firmware version.
