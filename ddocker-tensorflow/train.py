import os
import random
import numpy as np
import librosa
import tensorflow as tf
from sklearn.model_selection import train_test_split
from tqdm import tqdm

# =====================
# 目录
# =====================
WAKE_DIR = "/home/wake"
NOISE_DIR = "/home/noise"
OUT_DIR = "/home/data"

os.makedirs(OUT_DIR, exist_ok=True)

# =====================
# 音频参数
# =====================
SR = 16000
DURATION = 1
SAMPLES = SR * DURATION

N_MFCC = 16
FRAME_LEN = 0.025
FRAME_STEP = 0.010

# =====================
# 音频加载
# =====================
def load_audio(path):

    audio, _ = librosa.load(path, sr=SR)

    if len(audio) > SAMPLES:
        audio = audio[:SAMPLES]

    if len(audio) < SAMPLES:
        audio = np.pad(audio, (0, SAMPLES - len(audio)))

    return audio


# =====================
# 数据增强
# =====================
def augment(audio):

    audio = audio * random.uniform(0.8, 1.2)

    noise = np.random.randn(len(audio))
    audio = audio + 0.002 * noise

    shift = random.randint(-1000, 1000)
    audio = np.roll(audio, shift)

    return audio


# =====================
# MFCC
# =====================
def mfcc(audio):

    m = librosa.feature.mfcc(
        y=audio,
        sr=SR,
        n_mfcc=N_MFCC,
        n_fft=int(SR * FRAME_LEN),
        hop_length=int(SR * FRAME_STEP)
    ).T

    # 裁剪为 16x16
    if m.shape[0] > 16:
        m = m[:16]

    if m.shape[1] > 16:
        m = m[:, :16]

    return m


# =====================
# 数据集
# =====================
def load_dataset():

    X = []
    y = []

    print("Loading wake data...")

    for f in tqdm(os.listdir(WAKE_DIR)):

        if not f.endswith(".wav"):
            continue

        a = load_audio(os.path.join(WAKE_DIR, f))

        for _ in range(2):
            X.append(mfcc(augment(a)))
            y.append(1)

    print("Loading noise data...")

    for f in tqdm(os.listdir(NOISE_DIR)):

        if not f.endswith(".wav"):
            continue

        a = load_audio(os.path.join(NOISE_DIR, f))

        X.append(mfcc(a))
        y.append(0)

    X = np.array(X)[..., np.newaxis].astype(np.float32)
    y = np.array(y)

    return X, y


# =====================
# 小模型
# =====================
def build_model(shape):

    inp = tf.keras.layers.Input(shape=shape)

    x = tf.keras.layers.Conv2D(4, (3,3), padding="same", activation="relu")(inp)
    x = tf.keras.layers.DepthwiseConv2D((3,3), padding="same", activation="relu")(x)
    x = tf.keras.layers.Conv2D(8, (1,1), activation="relu")(x)

    x = tf.keras.layers.GlobalAveragePooling2D()(x)

    out = tf.keras.layers.Dense(2, activation="softmax")(x)

    return tf.keras.Model(inp, out)


# =====================
# 训练
# =====================
X, y = load_dataset()

X_train, X_val, y_train, y_val = train_test_split(
    X, y, test_size=0.2, random_state=42
)

model = build_model(X.shape[1:])

model.compile(
    optimizer=tf.keras.optimizers.Adam(0.001),
    loss="sparse_categorical_crossentropy",
    metrics=["accuracy"]
)

model.fit(
    X_train,
    y_train,
    validation_data=(X_val, y_val),
    epochs=30,
    batch_size=16
)


# =====================
# INT8量化
# =====================
def rep_data():

    for i in range(min(50, len(X_train))):

        yield [X_train[i:i+1].astype(np.float32)]


converter = tf.lite.TFLiteConverter.from_keras_model(model)

converter.optimizations = [tf.lite.Optimize.DEFAULT]

converter.representative_dataset = rep_data

converter.target_spec.supported_ops = [
    tf.lite.OpsSet.TFLITE_BUILTINS_INT8
]

converter.inference_input_type = tf.int8
converter.inference_output_type = tf.int8

tflite_model = converter.convert()

tflite_path = os.path.join(OUT_DIR, "wake_int8.tflite")

with open(tflite_path, "wb") as f:
    f.write(tflite_model)

print("TFLite size:", len(tflite_model)/1024, "KB")


# =====================
# 生成 model.cc
# =====================
cc_path = os.path.join(OUT_DIR, "model.cc")

with open(tflite_path, "rb") as f:
    data = f.read()

with open(cc_path, "w") as f:

    f.write('#include <stdint.h>\n')
    f.write('alignas(16) const unsigned char g_model[] = {\n')

    for i, b in enumerate(data):

        if i % 12 == 0:
            f.write("\n ")

        f.write("0x%02x," % b)

    f.write("\n};\n")
    f.write("const int g_model_len = %d;\n" % len(data))


print("model.cc generated")
print("Output path:", OUT_DIR)