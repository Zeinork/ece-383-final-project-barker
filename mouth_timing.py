"""Analyzes saved audio files (.wav) and determines the peaks in the data, which are approximately at every syllable in the speech. 
   Then, times the opening and closing of the mouth based on the peak timing."""

import soundfile as sf
import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import find_peaks, butter, filtfilt

import sounddevice as sd

def peak_timing(fs):
    print("Starting mouth timing determination...", flush=True)

    # Cycle throught the newly generated .wav files and read
    peak_times_list = []
    audio_files = [f"insult_{i}.wav" for i in range(3)] + ["final_statement.wav"]
    for insult_audio_file in audio_files:
    # Determine the peaks in the audio file (i.e. the syllables)
        audio, sr = sf.read(insult_audio_file) # Numpy array of audio samples, and the sample rate (Hz)
        if audio.ndim > 1: audio = audio.mean(axis=1) # Converts to mono if happens to be stereo file (average of two channels) 

        win = int(sr * 0.01)                      # Window = 10 ms worth of frames (ensured an integer)
        frames = len(audio) // win                # Finds number of frames in the audio file
        rms = np.sqrt((audio[:frames*win].reshape(frames, win) ** 2).mean(axis=1)) # Calculates the RMS of each frame (i.e. the average energy of each frame), necessary to avoid several false peaks

        b, a = butter(2, 8 / (fs / 2))             # ~8 Hz low-pass butterworth filter (2nd order)
        env = filtfilt(b, a, rms)                  # Double pass filtering avoids shifting peak timing
        env /= env.max()                           # Normalizes the entire envelope to 1.0 (so that height can be expressed as percentage)

        peaks, props = find_peaks(env, height=0.15, distance=int(0.12 * fs), prominence=0.05) # Determines the peaks
            # Height: 0.15 provides 15% of envelope being the cutoff
            # Distance: provides a minimum distance between peaks (120ms is approximately no more than 8 syllables per second, matching reality)
            # prominence: provides change in height a peak must stand out by from surroundings
            # TUNE THESE PARAMETERS TO GET THE BEST RESULTS FOR YOUR AUDIO FILES

        peak_times = peaks / fs                    # Converts the peak sample indices to times in seconds
        peak_times_list.append(peak_times)         # Adds the peak_times for this insult to the list of lists for all insults
    
    return peak_times_list  #return the array of lists for peak_times

def mouth_timing(peak_times):
    # (**TUNE**) Define the amount of time necessary to completely open or close the mouth (**TUNE**)

    full_act_time = 0.1

    open_times = []
    close_times = []
    schedule = []

    # Read through the array. Create a new open_list such that for each time in peak_times, this new list has either:
    # 1) Time - full_act_time
    # or 
    # 2) If there is less than 2*full_act_time between this peak and either the before or after peak, 
    #    take the shorter of the two and marker shorter_diff/2 before the peak
    # The peak_times will be the close_list, since I want it to open as it is about to say the word and close right after it says the word

    # Establishing a list of times that the robot should open its mouth at, 
    # accounting for if there is not enough time to fully actuate mouth between two syllables
    for i, peak_time in enumerate(peak_times):
        movement_time = full_act_time
        if i > 0:
            movement_time = min(movement_time, (peak_time - peak_times[i - 1]) / 2)
        if i + 1 < len(peak_times):
            movement_time = min(movement_time, (peak_times[i + 1] - peak_time) / 2)
        open_times.append(peak_time - movement_time)
        close_times.append(peak_time)

    # Create a fully schedule of times
    for open_time in open_times:
        schedule.append((float(open_time), "open"))
    for close_time in close_times:
        schedule.append((float(close_time), "close"))
    schedule.sort(key=lambda event: event[0])

    return schedule, open_times, close_times

def plot_peak_t(peak_times_list):
    # -------------------------------Copilot generated code (BEGIN)---------------------------------------
    audio_files = [f"insult_{i}.wav" for i in range(3)] + ["final_statement.wav"]
    if len(peak_times_list) != len(audio_files):
        raise ValueError(f"Expected peak times for {len(audio_files)} audio files.")

    fig, axes = plt.subplots(len(audio_files), 1, figsize=(12, 10))
    for ax, audio_file, peak_times in zip(axes, audio_files, peak_times_list):
        audio, sr = sf.read(audio_file)
        if audio.ndim > 1:
            audio = audio.mean(axis=1)

        times = np.arange(len(audio)) / sr
        ax.plot(times, audio, linewidth=0.5)
        for peak_time in peak_times:
            ax.axvline(peak_time, color="red", linestyle="--", alpha=0.7)

        ax.set_title(audio_file)
        ax.set_ylabel("Amplitude")
        ax.grid(True, alpha=0.3)

    axes[-1].set_xlabel("Time (seconds)")
    fig.tight_layout()
    plt.show()
    # -------------------------------Copilot generated code (END)---------------------------------------

def plot_mouth_t(audio_file, open_times, close_times):
    #---------------------------------Copilot generated code (BEGIN)------------------------------------
    audio, sample_rate = sf.read(audio_file)
    if audio.ndim > 1:
        audio = audio.mean(axis=1)

    audio_times = np.arange(len(audio)) / sample_rate
    fig, ax = plt.subplots(figsize=(12, 4))
    ax.plot(audio_times, audio, color="steelblue", linewidth=0.5, label="Audio")

    for i, open_time in enumerate(open_times):
        ax.axvline(
            float(open_time),
            color="green",
            linestyle="--",
            alpha=0.8,
            label="Open" if i == 0 else None,
        )
    for i, close_time in enumerate(close_times):
        ax.axvline(
            float(close_time),
            color="red",
            linestyle=":",
            alpha=0.8,
            label="Close" if i == 0 else None,
        )

    ax.set_title(audio_file)
    ax.set_xlabel("Time (seconds)")
    ax.set_ylabel("Amplitude")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    plt.show()
#---------------------------Copilot Generated Code (END)-------------------------------------------

if __name__ == "__main__":
    # Determining Peaks
    fs = 100
    peak_times_list = peak_timing(fs)
    plot_peak_t(peak_times_list)

    # Determining Open and Close Times
    audio_files = [f"insult_{i}.wav" for i in range(3)] + ["final_statement.wav"]
    for audio_file, peak_times in zip(audio_files, peak_times_list):
        schedule, open_times, close_times = mouth_timing(peak_times)
        plot_mouth_t(audio_file, open_times, close_times)
        print(f"{audio_file} schedule: {schedule}")

"""POTENTIAL FIXES FOR LATER:
1) Make it so that the peak amplitudes are also returned
2) Fix it so that the "s" sounds (or whatever is causing a few extra peaks) are filtered out
"""



#OLD open_close_timing() open and close times determination
    #for i, peak_time in enumerate(peak_times):
        #if i==0 and (peak_times[i+1]-peak_time)/2<full_act_time:
                #min_diff = peak_times[i+1]-peak_time
                #open_time = peak_time-(min_diff/2)
        #elif i==len(peak_times)-1 and (peak_time-peak_times[i-1])/2<full_act_time:
                #min_diff = peak_time-peak_times[i-1]
                #open_time = peak_time-(min_diff/2)
        #elif ((peak_time-peak_times[i-1])/2<full_act_time or (peak_times[i+1]-peak_time)/2<full_act_time):
            #min_diff = min(peak_time-peak_times[i-1], peak_times[i+1]-peak_time)
            #open_time = peak_time-(min_diff/2)
        #else:
            #open_time = peak_time - full_act_time
        #open_times.append(open_time)       
    #for  i, peak_time in enumerate(peak_times):
        #close_time = peak_time
        #close_times.append(close_time)