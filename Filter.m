clc; clear; close all;
%% PARAMETERS fs	= 16000;
duration = 5;
c	= 343;
r	= 0.04;

%% RECORD
recObj = audiorecorder(fs, 16, 1);
disp('=== STAY SILENT for 1 second, then speak ==='); recordblocking(recObj, duration);
disp('Done.');
x = getaudiodata(recObj);
% Pre-emphasis
x = filter([1 -0.97], 1, x);
x = x / (max(abs(x)) + 1e-6); n = length(x);
%% ADD NOISE
pure_noise = 0.1 * randn(size(x)); noisy = x + pure_noise;
%% 6-MIC ARRAY
mic_angles = linspace(0, 2*pi, 6);
mic_pos	= r * [cos(mic_angles); sin(mic_angles)];

theta = 0;
src = [cos(theta); sin(theta)]; t_vec = (0:n-1)'/fs;
mic_sig = zeros(n, length(mic_angles)); for m = 1:length(mic_angles)
delay_time  = (mic_pos(:,m)' * src) / c;
delayed	= interp1(t_vec, noisy, t_vec - delay_time, 'linear', 0); mic_sig(:,m) = delayed + 0.02 * randn(n,1);
end
%% DELAY-AND-SUM
das = zeros(n,1);
for m = 1:length(mic_angles) delay_time = (mic_pos(:,m)' * src) / c;
aligned		= interp1(t_vec, mic_sig(:,m), t_vec + delay_time, 'linear', 0); das	= das + aligned;
end
das = das / length(mic_angles);
%% BANDPASS
 
[b,a] = butter(6, [80 4000]/(fs/2), 'bandpass'); filtered = filtfilt(b, a, das);
% Reference for SNR x_filtered = filtfilt(b, a, x);

%% ================= WIENER FILTER =================
NFFT = 512; hop = 128; win_len = 512; win = hann(win_len, 'periodic'); num_frames = floor((n - win_len)/hop); clean_out = zeros(n,1);
weight_acc = zeros(n,1);

% Noise estimate
noise_psd = zeros(NFFT,1); for k = 1:min(10,num_frames)
idx = (k-1)*hop + (1:win_len);
F = fft(filtered(idx).*win, NFFT); noise_psd = noise_psd + abs(F).^2;
end
noise_psd = noise_psd / min(10,num_frames);
alpha = 0.98;
beta = 1.0;
floor_val = 0.05;
prev_SNR = ones(NFFT,1); for k = 1:num_frames
idx = (k-1)*hop + (1:win_len); frame = filtered(idx).*win;

F = fft(frame, NFFT); Y = abs(F).^2;
gamma = Y ./ (noise_psd + 1e-10);
xi = alpha*prev_SNR + (1-alpha)*max(gamma-1,0);
H = (xi ./ (1+xi)).^beta; H = max(H, floor_val);
F_clean = H .* F;
if mean(gamma) < 1.5
noise_psd = 0.95*noise_psd + 0.05*Y; end
 
prev_SNR = abs(F_clean).^2 ./ (noise_psd + 1e-10);

f_clean = real(ifft(F_clean, NFFT)); f_clean = f_clean(1:win_len).*win;

clean_out(idx) = clean_out(idx) + f_clean; weight_acc(idx) = weight_acc(idx) + win.^2;
end

clean_out = clean_out ./ (weight_acc + 1e-8);

%% -- AMPLIFIER (ONLY FINAL) --
gain = 4.0;
final_out = clean_out * gain;

% Normalise for playback
play_out = final_out / (max(abs(final_out)) + 1e-6);

%% ================= SNR =================
snr_raw = 10*log10(sum(x.^2) / sum(pure_noise.^2)); snr_das = 10*log10(sum(x.^2) / sum((das - x).^2));
snr_final = 10*log10(sum(x_filtered.^2) / ... sum((clean_out - x_filtered).^2));

fprintf('\n====== SNR REPORT ======\n');
fprintf('Raw Noisy : %.2f dB\n', snr_raw); fprintf('After DAS : %.2f dB\n', snr_das); fprintf('Final	: %.2f dB\n', snr_final); fprintf('Improvement: %.2f dB\n', snr_final - snr_raw); fprintf('========================\n');

%% PLAYBACK
disp('Playing Original...'); sound(x,fs); pause(duration+0.5); disp('Playing Noisy...'); sound(noisy,fs); pause(duration+0.5); disp('Playing Beamformed...'); sound(das,fs); pause(duration+0.5); disp('Playing Final...'); sound(play_out,fs);

%% PLOTS
t = (0:n-1)/fs;
figure;
subplot(4,1,1); plot(t,x); title('Original');
subplot(4,1,2); plot(t,noisy); title('Noisy'); subplot(4,1,3); plot(t,das); title('Beamformed'); subplot(4,1,4); plot(t,play_out); title('Final Output');
 

figure;
bar([snr_raw snr_das snr_final]); set(gca,'XTickLabel',{'Noisy','DAS','Final'}); ylabel('SNR (dB)');
title('SNR Improvement'); grid on;
disp('=== DONE ===');
