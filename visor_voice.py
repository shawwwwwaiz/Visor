import json
import queue
import time

import serial
import sounddevice as sd
from vosk import Model, KaldiRecognizer

PORT = "COM5"                                  
MODEL_PATH = "vosk-model-small-en-us-0.15"     

esp = serial.Serial(PORT, 115200)
time.sleep(2)                                 

model = Model(MODEL_PATH)
phrases = '["visor open", "visor close", "[unk]"]'
rec = KaldiRecognizer(model, 16000, phrases)   

audio = queue.Queue()

def on_audio(indata, frames, time_info, status):
    audio.put(bytes(indata))

with sd.RawInputStream(samplerate=16000, blocksize=4000, dtype="int16",
                       channels=1, callback=on_audio):
    print("Listening... say 'visor open' or 'visor close'")

    while True:
        if rec.AcceptWaveform(audio.get()):
            text = json.loads(rec.Result())["text"]
            if not text:
                continue
            print("Heard:", text)

            if "visor" in text and "open" in text:
                esp.write(b"c")                
                print("-> OPEN")
            elif "visor" in text and "close" in text:
                esp.write(b"o")                
                print("-> CLOSE")