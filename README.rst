============================================================
NOVAVOX: Adaptive Neural Environment Audio Processing System
============================================================

**Capstone Project — Thapar Institute of Engineering and Technology**

.. image:: assets/hardware_assembly.jpg
   :alt: Assembled NOVAVOX Hardware
   :align: center
   :width: 600px

Overview
========
Speech perception in noisy environments remains a critical challenge for individuals with hearing impairment. Conventional hearing aids predominantly rely on uniform signal amplification, enhancing both desired speech signals and ambient noise, thereby compromising speech intelligibility in dynamic settings like classrooms, workplaces, and public spaces [cite: 1, 2]. 

**NOVAVOX** addresses these limitations as an adaptive neural environment audio processing system. By integrating a circular MEMS microphone array and advanced digital
signal processing techniques, NOVAVOX employs directional beamforming to selectively enhance speech signals while suppressing peripheral noise.

Key Features
============
* **Directional Audio Capability:** Uses a circular microphone array and Delay-and-Sum beamforming to isolate and focus on target sound sources [cite: 1, 2].
* **Effective Noise Reduction:** Implements real-time DSP, including LMS adaptive filtering, FIR/IIR filters, and spectral subtraction, to remove non-stationary background noise [cite: 1, 2].
* **Intelligent Mode-Switching:** Features a touch-based user interface for seamless switching between environments [cite: 1, 2]:
  * **Quiet Mode:** Gentle, conservative amplification for low-noise environments [cite: 1, 2].
  * **Noisy Mode:** Aggressive spatial averaging and noise suppression [cite: 1, 2].
  * **Directional Mode:** Beamforms toward the loudest microphone [cite: 1, 2].

Repository Contents
===================
* ``main.cpp``: The core C++ firmware designed for the Teensy 4.0 Development Board. This handles real-time I2S digital audio capture, frame buffering, spatial filtering/beamforming algorithms, and touch-sensor state logic for mode control.
* ``Filter.m``: A MATLAB simulation and validation script. It generates synthetic multi-channel noise profiles, tests delay-and-sum beamformer algorithms, implements Wiener filtering for spectral subtraction, and outputs quantitative Signal-to-Noise Ratio (SNR) improvement reports [cite: 1, 2].

Hardware Architecture
=====================
The system is built using high-performance, low-latency microelectronics optimized for portable audio processing [cite: 1, 2]:

* **Processing Core:** PJRC Teensy 4.0 Development Board (Ultra-fast 600MHz Microcontroller) [cite: 1, 2]
* **Audio Input:** 3x INMP441 I2S MEMS Microphones (Configured in a circular array) [cite: 1, 2]
* **Audio Output:** PCM5102A I2S DAC Module with LM358 Op-Amp conditioning [cite: 1, 2]
* **Power Management:** 18650 3.7V Li-ion Battery, TP4056 Charging Module, MT3608 Boost Converter (5V), and AMS1117 Voltage Regulator (3.3V) [cite: 1, 2]
* **User Interface:** TTP223 Capacitive Touch Sensor for mode switching [cite: 1, 2]

.. image:: assets/block_diagram.png
   :alt: System Block Diagram
   :align: center
   :width: 600px

Project Implementation Flow
===========================
1. **Audio Acquisition:** Spatial audio is captured simultaneously via the 3-MEMS circular array [cite: 1, 2].
2. **Signal Preprocessing:** Includes hardware anti-aliasing, signal normalization, and frame windowing for DSP [cite: 1, 2].
3. **Beamforming:** Applies delay-and-sum algorithms based on the calculated Direction of Arrival (DOA) to align and enhance the primary target signal [cite: 1, 2].
4. **Noise Suppression:** Runs LMS filtering and adaptive gain control (AGC) to maintain consistent loudness while scrubbing background noise [cite: 1, 2].

Team Members
============
* Chirag Prasad (102322021) [cite: 1, 2]
* Pakhi Singhal (102305034) [cite: 1, 2]
* Gurmehak Kaur Bakshi (102305033) [cite: 1, 2]
* Arpita Singh (102315298) [cite: 1, 2]
* Taran Pahuja (102303409) [cite: 1, 2]

**Mentorship:** Dr. Deepti Mittal & Dr. Arun Kr. Chatterjee [cite: 1, 2]
