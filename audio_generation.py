"""This code tests the audio_generation() function from insult_phase.py. I creates .wav files of a series of insults and a final statement.
These can be rewritten if desired. The team name and speech rate can also be changed down in main."""

import pyttsx3 as tts


def audio_generation(team):
    print("Starting audio generation...", flush=True)
    engine = tts.init()
    engine.setProperty("rate", 110)  # SET THE SPEECH SPEED HERE (in words per minute)

    # Cycle through a series of string insults in a defined list 
    insults = [
        "The only thing worse than your coding skills is your taste in sports teams.",
        "Either you don't understand basketball or you don't understand fashion, because you really should not wear that color.",
        "I would rather have only 3 degrees of freedom than cheer for your trash basketball team.",
    ]
    final_insult = [
        "Ha. Ha. Ha. Now leave puny {team} fan."
    ]
    final_statement = [
            "Oh. You are still here? I have run out of insults. Time to say them again."
    ]

    # Generate each of these wave files named "insult_1.wav", "insult_2.wav", etc.

    for i, text in enumerate(insults):
        filename = f"insult_{i}.wav"
        text = text + f" {final_insult[0].format(team=team)}"
        print(f"Queueing {filename}", flush=True)
        engine.save_to_file(text, filename)
        #engine.runAndWait()  # Wait for queued audio files to finish generating
    print("Queueing final_statement.wav", flush=True)
    filename = f"final_statement.wav"
    text = final_statement[0]
    engine.save_to_file(text, filename)
    print("Generating audio...", flush=True)
    engine.runAndWait()  # Finish generating the file before reading it
    print("Audio generation finished.", flush=True)

    # Can use this command to read audio files later for plotting or outputting: 
    # audio, sr = sf.read("speech.wav")
    # The following commands take the outputs from the previous command and play them through the speakers.
    # import sounddevice as sd
    # sd.play(audio, sr)  # Play through the speakers
    # sd.wait()          # Wait until playback finishes


    return

if __name__ == "__main__":
    team = "you en see" # UNC, but spelled more phonetically
    speech_rate = 110 # Speed of speech in .wav files (Words per minute)
    audio_generation(team)


"""POTENTIAL FIXES FOR LATER:
1) Change speech rate so that the motor can actuate fast enough to keep up.
"""