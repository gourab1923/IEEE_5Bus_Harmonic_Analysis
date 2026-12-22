# Harmonic Analysis and Mitigation of IEEE 5-Bus Power System Using MATLAB

## Project Overview

This project focuses on the **harmonic analysis and mitigation of an IEEE 5-Bus Power System** using MATLAB/Simulink. The primary objective is to investigate the impact of nonlinear loads on power quality, identify harmonic distortions in the electrical network, and implement suitable mitigation techniques to improve the overall system performance.

Harmonics are voltage and current components whose frequencies are integer multiples of the fundamental frequency. They are commonly introduced by nonlinear electrical devices such as power electronic converters, rectifiers, and variable frequency drives. Excessive harmonic distortion can lead to overheating, increased power losses, equipment malfunction, and reduced system efficiency.

The IEEE 5-Bus test system is used as the reference network to study harmonic propagation, evaluate power quality, and demonstrate the effectiveness of harmonic mitigation techniques.

## Objectives

- Model the IEEE 5-Bus power system using MATLAB/Simulink.
- Perform harmonic analysis under different loading conditions.
- Investigate the effects of nonlinear loads on voltage and current waveforms.
- Calculate Total Harmonic Distortion (THD).
- Identify dominant harmonic components in the system.
- Analyze harmonic propagation across different buses.
- Implement suitable harmonic mitigation techniques.
- Compare system performance before and after mitigation.
- Improve voltage quality and reduce harmonic distortion.

## Software and Tools

- **MATLAB** – Numerical computation and signal analysis.
- **Simulink** – Power system modeling and simulation.
- **Simscape Electrical / Specialized Power Systems** – Electrical network modeling.
- **Powergui** – Power system analysis and FFT-based harmonic measurement.
- **MATLAB FFT Analysis** – Frequency spectrum and harmonic evaluation.

## System Description

The IEEE 5-Bus system consists of interconnected buses, transmission lines, generators, transformers, and electrical loads. It provides a simplified test environment for evaluating power system behavior and harmonic disturbances.

The system is modeled in MATLAB/Simulink to investigate the effects of nonlinear loads and analyze the resulting harmonic distortion at different network locations.

## Methodology

### 1. IEEE 5-Bus System Modeling
Develop the IEEE 5-Bus network in MATLAB/Simulink by configuring generators, transmission lines, transformers, and loads according to the selected system parameters.

### 2. Harmonic Generation
Introduce nonlinear loads into the network to generate harmonic components and observe their impact on the electrical system.

### 3. Harmonic Analysis
Perform frequency-domain analysis using FFT tools to identify the fundamental frequency and higher-order harmonics.

### 4. THD Calculation
Evaluate Total Harmonic Distortion for voltage and current signals to quantify the power quality degradation.

\[
THD_V=\frac{\sqrt{\sum_{h=2}^{\infty}V_h^2}}{V_1}\times100\%
\]

\[
THD_I=\frac{\sqrt{\sum_{h=2}^{\infty}I_h^2}}{I_1}\times100\%
\]

Where:

- \(V_1\), \(I_1\): Fundamental voltage and current components.
- \(V_h\), \(I_h\): Voltage and current components of the h-th harmonic order.

### 5. Harmonic Mitigation
Implement appropriate harmonic reduction techniques, such as:

- Passive harmonic filters.
- Active Power Filters (APF).
- Shunt compensation techniques.
- Suitable filter parameter optimization.

The actual mitigation technique depends on the configuration implemented in the simulation model.

### 6. Performance Comparison
Compare the harmonic spectrum, voltage waveform, current waveform, and THD values before and after mitigation to evaluate the effectiveness of the proposed solution.

## Harmonic Mitigation Strategy

The mitigation stage aims to reduce unwanted harmonic components while maintaining stable system operation.

Depending on the implemented configuration, filtering techniques can be used to suppress dominant harmonic frequencies and improve the quality of voltage and current waveforms.

The effectiveness of mitigation is evaluated through:

- Reduction in voltage THD.
- Reduction in current THD.
- Improved waveform characteristics.
- Reduced harmonic components.
- Improved overall power quality.

## Expected Results

The simulation and analysis are intended to demonstrate:

1. Harmonic generation due to nonlinear loads.
2. Frequency spectrum of voltage and current signals.
3. THD measurements at different buses.
4. Identification of dominant harmonic orders.
5. Harmonic reduction after implementing mitigation techniques.
6. Comparison of system performance before and after mitigation.

## Project Structure

```text
IEEE-5-Bus-Harmonic-Analysis/
│
├── MATLAB_Model/
│   ├── IEEE_5_Bus_Model.slx
│   └── Supporting_Models/
│
├── MATLAB_Scripts/
│   ├── Harmonic_Analysis.m
│   ├── THD_Calculation.m
│   └── FFT_Analysis.m
│
├── Mitigation/
│   ├── Filter_Design.m
│   └── Mitigated_System.slx
│
├── Results/
│   ├── Voltage_Waveforms/
│   ├── Current_Waveforms/
│   ├── Harmonic_Spectrum/
│   └── THD_Comparison/
│
├── Documentation/
│
└── README.md
```

*Note: The directory structure is a suggested organization and should be adjusted according to the actual project files.*

## Applications

- Electrical power quality assessment.
- Harmonic distortion analysis in transmission networks.
- Nonlinear load impact evaluation.
- Harmonic filter design and optimization.
- Power system simulation and research.
- Analysis of modern power electronic-based electrical networks.

## Conclusion

This project provides a simulation-based approach to understanding harmonic distortion and its mitigation in an IEEE 5-Bus power system. MATLAB/Simulink is utilized to model the electrical network, investigate harmonic behavior, measure THD, and evaluate suitable mitigation techniques.

The comparative analysis before and after mitigation helps demonstrate the importance of harmonic reduction in maintaining reliable, efficient, and high-quality electrical power systems.

## Author

**Sourav Mahapatra**

B.Tech – Electronics and Communication Engineering

## Keywords

`IEEE 5-Bus System` `MATLAB` `Simulink` `Harmonic Analysis` `Power Quality` `THD` `FFT Analysis` `Harmonic Mitigation` `Passive Filter` `Active Power Filter` `Power Systems`
