#!/usr/bin/env python3
"""
training_script.py

End-to-end training & ESP32-S3 TFLite Micro export pipeline for the 64-point,
4-channel (x_norm, z_norm, dx, dz) Magic Wand spell dataset.

Features:
  - Loads captures from data/raw/subjectXX/gesture_<label>/recNNNN.json and
    computes their features from the raw IMU readings with the PC build of the
    wand's own normalizer (training/wand_capture.py; build it with
    test/run_host_tests.ps1), so a normalizer change needs no new captures
  - Maps labels to exact GestureType enum indices in main/data_types.h (0 = negative/none)
  - Splits by subject (zero cadence leakage across subjects; stratified fallback if 1 subject)
  - Applies physics-valid 2D augmentations (rotation +/-15 deg, aspect stretch 0.8-1.25x,
    endpoint trim jitter, light sensor noise) — NEVER mirrors X or Z!
  - Builds a compact Depthwise-Separable Conv2D [1, 64, 1, 4] compatible with ESP-NN SIMD
  - Exports full-integer INT8 .tflite and generates main/model.cpp directly
"""

import argparse
import os
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
import tensorflow as tf
from tensorflow.keras import layers, models

import wand_capture  # Same folder: capture files and the wand's normalizer

SAMPLES_PER_GESTURE = 64
CHANNELS = 4

# Must match GestureType enum ordering in main/data_types.h!
CLASS_ORDER = [
    "negative",           # 0: GESTURE_NONE (non-spell / pickup / walking / fidgeting)
    "lumos",              # 1: GESTURE_LUMOS
    "nox",                # 2: GESTURE_NOX
    "avada_kedavra",      # 3: GESTURE_AVADA_KEDAVRA
    "arresto_momentum",   # 4: GESTURE_ARRESTO_MOMENTUM
    "aparecium",          # 5: GESTURE_APARECIUM
    "expecto_patronum",   # 6: GESTURE_EXPECTO_PATRONUM
    "wingardium_leviosa", # 7: GESTURE_WINGARDIUM_LEVIOSA
    "expelliarmus",       # 8: GESTURE_EXPELLIARMUS
    "riddikulus",         # 9: GESTURE_RIDDIKULUS (optional)
    "morsmorde",          # 10: GESTURE_MORSMORDE (optional)
]

LABEL_ALIASES = {
    "none": "negative",
    "unknown": "negative",
    "noise": "negative",
}


def load_capture_sample(path: Path, wand_features: bool) -> np.ndarray:
    """One capture's 64x4 features. By default they are recomputed from its raw
    readings with the PC build of the wand's normalizer (training/wand_capture.py),
    so a normalizer change needs no new captures. wand_features: use the
    features the wand computed at capture time instead."""
    cap = wand_capture.load(path)
    if wand_features:
        if cap.get("features") is None:
            raise ValueError("the wand rejected it")
        arr = np.asarray(cap["features"], dtype=np.float32)
    else:
        arr, _ = wand_capture.normalize(cap)
        if arr is None:
            raise ValueError("the current normalizer rejects it")
    if arr.shape != (SAMPLES_PER_GESTURE, CHANNELS):
        raise ValueError(f"expected shape {(SAMPLES_PER_GESTURE, CHANNELS)}, got {arr.shape}")
    return arr


def load_dataset(raw_dir: Path, wand_features: bool = False) -> Tuple[np.ndarray, np.ndarray, np.ndarray, List[str]]:
    X_list: List[np.ndarray] = []
    y_list: List[int] = []
    subjects: List[str] = []

    present_classes = set()
    for subject_dir in sorted(raw_dir.glob("subject*")):
        if not subject_dir.is_dir():
            continue
        subj = subject_dir.name
        # rejected/ (captures the wand turned down) is not a gesture_* folder: never trained on.
        for gesture_dir in sorted(subject_dir.glob("gesture_*")):
            if not gesture_dir.is_dir():
                continue
            raw_label = gesture_dir.name.replace("gesture_", "", 1).lower()
            label = LABEL_ALIASES.get(raw_label, raw_label)
            if label not in CLASS_ORDER:
                print(f"SKIP unknown label folder: {gesture_dir} ('{label}' not in CLASS_ORDER)")
                continue
            cls_idx = CLASS_ORDER.index(label)
            for rec in sorted(gesture_dir.glob("rec*.json")):
                try:
                    sample = load_capture_sample(rec, wand_features)
                    X_list.append(sample)
                    y_list.append(cls_idx)
                    subjects.append(subj)
                    present_classes.add(cls_idx)
                except Exception as exc:
                    print(f"WARN skipping {rec}: {exc}")

    if not X_list:
        raise RuntimeError(f"No usable captures found under {raw_dir}")

    # Determine output head size (covers highest present enum index + 1)
    num_classes = max(present_classes) + 1
    active_names = CLASS_ORDER[:num_classes]

    X = np.stack(X_list, axis=0)
    y = np.asarray(y_list, dtype=np.int32)
    subj_arr = np.asarray(subjects)
    return X, y, subj_arr, active_names


def recompute_tangents_and_renorm(xy: np.ndarray) -> np.ndarray:
    """Re-centers, isotropically scales, and recomputes unit tangents (dx, dz)."""
    xy = xy - np.mean(xy, axis=0, keepdims=True)
    rms = float(np.sqrt(np.mean(np.sum(xy ** 2, axis=1))))
    xy = xy / max(rms, 0.15)

    n = xy.shape[0]
    d = np.zeros_like(xy)
    d[0] = xy[1] - xy[0]
    d[-1] = xy[-1] - xy[-2]
    d[1:-1] = xy[2:] - xy[:-2]
    norms = np.linalg.norm(d, axis=1, keepdims=True)
    d = np.where(norms > 1e-6, d / np.maximum(norms, 1e-6), 0.0)
    return np.concatenate([xy, d], axis=1).astype(np.float32)


def augment_sample(sample: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """
    Physics-valid 2D spell augmentation (NO horizontal or vertical mirroring!).
      - Rotation +/-15 deg (crooked drawing plane)
      - Independent X/Z aspect stretch 0.80x..1.25x
      - Endpoint trim jitter (+/-4 samples) re-interpolated to 64 pts
      - Mild Gaussian coordinate jitter
    """
    xy = sample[:, :2].copy()

    # 1. Endpoint crop jitter
    c_start = int(rng.integers(0, 5))
    c_end = SAMPLES_PER_GESTURE - int(rng.integers(0, 5))
    if c_end - c_start >= 40:
        sub = xy[c_start:c_end]
        src_t = np.linspace(0.0, 1.0, len(sub))
        dst_t = np.linspace(0.0, 1.0, SAMPLES_PER_GESTURE)
        xy = np.column_stack([np.interp(dst_t, src_t, sub[:, 0]), np.interp(dst_t, src_t, sub[:, 1])])

    # 2. Aspect stretch
    sx = rng.uniform(0.80, 1.25)
    sz = rng.uniform(0.80, 1.25)
    xy[:, 0] *= sx
    xy[:, 1] *= sz

    # 3. 2D rotation (+/-15 deg)
    ang = np.deg2rad(rng.uniform(-15.0, 15.0))
    ca, sa = np.cos(ang), np.sin(ang)
    rot = np.array([[ca, -sa], [sa, ca]], dtype=np.float32)
    xy = xy @ rot.T

    # 4. Mild jitter
    xy += rng.normal(0.0, 0.03, size=xy.shape).astype(np.float32)

    return recompute_tangents_and_renorm(xy)


def build_augmented_dataset(
    X: np.ndarray, y: np.ndarray, factor: int, seed: int = 42
) -> Tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    X_out = [X]
    y_out = [y]
    for _ in range(factor):
        aug = np.stack([augment_sample(s, rng) for s in X], axis=0)
        X_out.append(aug)
        y_out.append(y)
    X_all = np.concatenate(X_out, axis=0)
    y_all = np.concatenate(y_out, axis=0)
    perm = rng.permutation(len(X_all))
    return X_all[perm], y_all[perm]


def split_train_val(
    X: np.ndarray, y: np.ndarray, subjects: np.ndarray, val_ratio: float = 0.2, seed: int = 42
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    unique_subjs = np.unique(subjects)
    rng = np.random.default_rng(seed)

    if len(unique_subjs) >= 3:
        # Subject-disjoint validation split (zero personal-cadence leakage)
        n_val_subj = max(1, int(round(len(unique_subjs) * val_ratio)))
        val_subjs = set(rng.choice(unique_subjs, size=n_val_subj, replace=False))
        val_mask = np.isin(subjects, list(val_subjs))
        print(f"Using subject-disjoint split: val subjects = {sorted(val_subjs)}")
        return X[~val_mask], y[~val_mask], X[val_mask], y[val_mask]

    print(
        f"WARN: Only {len(unique_subjs)} subject(s) found; using chronological tail split per class "
        "(collect 3+ subjects/sessions for leak-free validation)."
    )
    train_idx, val_idx = [], []
    for cls in np.unique(y):
        idxs = np.where(y == cls)[0]
        n_val = max(1, int(round(len(idxs) * val_ratio)))
        train_idx.extend(idxs[:-n_val])
        val_idx.extend(idxs[-n_val:])
    return X[train_idx], y[train_idx], X[val_idx], y[val_idx]


def build_esp_nn_model(num_classes: int) -> tf.keras.Model:
    """
    Compact Depthwise-Separable Conv2D using input shape [64, 1, 4].
    Maps directly onto ESP32-S3 ESP-NN INT8 SIMD kernels (<25 KB flash, <20 KB arena, <5 ms).
    """
    inputs = layers.Input(shape=(SAMPLES_PER_GESTURE, 1, CHANNELS), name="wand_2d_path")

    x = layers.Conv2D(16, kernel_size=(5, 1), strides=(2, 1), padding="same", use_bias=False)(inputs)
    x = layers.BatchNormalization()(x)
    x = layers.ReLU()(x)

    x = layers.DepthwiseConv2D(kernel_size=(5, 1), strides=(2, 1), padding="same", use_bias=False)(x)
    x = layers.BatchNormalization()(x)
    x = layers.ReLU()(x)
    x = layers.Conv2D(32, kernel_size=(1, 1), padding="same", use_bias=False)(x)
    x = layers.BatchNormalization()(x)
    x = layers.ReLU()(x)

    x = layers.DepthwiseConv2D(kernel_size=(5, 1), strides=(2, 1), padding="same", use_bias=False)(x)
    x = layers.BatchNormalization()(x)
    x = layers.ReLU()(x)
    x = layers.Conv2D(48, kernel_size=(1, 1), padding="same", use_bias=False)(x)
    x = layers.BatchNormalization()(x)
    x = layers.ReLU()(x)

    x = layers.GlobalAveragePooling2D()(x)
    x = layers.Dropout(0.30)(x)
    x = layers.Dense(32, activation="relu")(x)
    outputs = layers.Dense(num_classes, activation="softmax", name="spell_probs")(x)

    model = models.Model(inputs, outputs)
    model.compile(
        optimizer=tf.keras.optimizers.Adam(learning_rate=1e-3),
        loss="sparse_categorical_crossentropy",
        metrics=["accuracy"],
    )
    return model


def export_int8_tflite_and_cpp(
    model: tf.keras.Model,
    X_calib: np.ndarray,
    tflite_path: Path,
    cpp_out_path: Path,
) -> None:
    def representative_dataset():
        n = min(len(X_calib), 300)
        for i in range(n):
            yield [X_calib[i : i + 1].astype(np.float32)]

    converter = tf.lite.TFLiteConverter.from_keras_model(model)
    converter.optimizations = [tf.lite.Optimize.DEFAULT]
    converter.representative_dataset = representative_dataset
    converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
    converter.inference_input_type = tf.int8
    converter.inference_output_type = tf.int8

    tflite_bytes = converter.convert()
    tflite_path.parent.mkdir(parents=True, exist_ok=True)
    tflite_path.write_bytes(tflite_bytes)
    print(f"Exported INT8 TFLite model -> {tflite_path} ({len(tflite_bytes)} bytes)")

    # Write main/model.cpp directly
    hex_lines = []
    for i in range(0, len(tflite_bytes), 12):
        chunk = tflite_bytes[i : i + 12]
        hex_lines.append("    " + ", ".join(f"0x{b:02x}" for b in chunk) + ",")

    cpp_content = (
        "// Auto-generated by training/training_script.py — DO NOT EDIT MANUALLY\n"
        "#include \"model.h\"\n\n"
        "alignas(16) const unsigned char g_model[] = {\n"
        + "\n".join(hex_lines)
        + "\n};\n"
        f"const unsigned int g_model_len = {len(tflite_bytes)};\n"
    )
    cpp_out_path.parent.mkdir(parents=True, exist_ok=True)
    cpp_out_path.write_text(cpp_content, encoding="utf-8")
    print(f"Generated C++ model array -> {cpp_out_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Train Magic Wand 64x1x4 INT8 Conv2D model")
    parser.add_argument("--data-dir", type=Path, default=Path("data/raw"))
    parser.add_argument("--aug-factor", type=int, default=8, help="Synthetic augmented copies per training capture")
    parser.add_argument("--epochs", type=int, default=60)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--tflite-out", type=Path, default=Path("training/magic_wand_int8.tflite"))
    parser.add_argument("--cpp-out", type=Path, default=Path("main/model.cpp"))
    parser.add_argument("--wand-features", action="store_true",
                        help="train on the features the wand computed at capture time instead of "
                             "recomputing them from the raw readings")
    args = parser.parse_args()

    if not args.wand_features:
        print(f"Normalizer: {wand_capture.library_path()} {wand_capture.normalizer_settings()}")
    X, y, subjects, class_names = load_dataset(args.data_dir, args.wand_features)
    num_classes = len(class_names)
    print(f"Loaded {len(X)} captures across {num_classes} classes: {class_names}")

    X_tr, y_tr, X_val, y_val = split_train_val(X, y, subjects)
    X_tr_aug, y_tr_aug = build_augmented_dataset(X_tr, y_tr, factor=args.aug_factor)

    # Reshape to [N, 64, 1, 4] for 2D ESP-NN Conv2D
    X_tr_4d = X_tr_aug[:, :, np.newaxis, :]
    X_val_4d = X_val[:, :, np.newaxis, :]

    model = build_esp_nn_model(num_classes)
    model.summary()

    callbacks = [
        tf.keras.callbacks.EarlyStopping(monitor="val_loss", patience=10, restore_best_weights=True),
        tf.keras.callbacks.ReduceLROnPlateau(monitor="val_loss", factor=0.5, patience=4, min_lr=1e-5),
    ]

    model.fit(
        X_tr_4d,
        y_tr_aug,
        validation_data=(X_val_4d, y_val),
        batch_size=args.batch_size,
        epochs=args.epochs,
        callbacks=callbacks,
        verbose=1,
    )

    val_probs = model.predict(X_val_4d, verbose=0)
    val_preds = np.argmax(val_probs, axis=1)
    cm = tf.math.confusion_matrix(y_val, val_preds, num_classes=num_classes).numpy()
    acc = float(np.mean(val_preds == y_val))
    print(f"\nValidation Accuracy (unaugmented real captures): {acc * 100:.2f}%")
    print("Confusion Matrix (rows=true, cols=pred):")
    print(cm)

    export_int8_tflite_and_cpp(model, X_tr_4d, args.tflite_out, args.cpp_out)


if __name__ == "__main__":
    main()
