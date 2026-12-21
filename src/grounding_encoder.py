"""Layer 2 of grounding: a sentence-transformer encoder that scores an operator phrase against one prototype per object (row M868).

    prototypes = build_prototypes(["beaker", "hotplate", "bench"])     # {name: unit vector}; the mean of the name's and the OBJECT_SYNONYMS words' vectors
    ranking = rank("flask", prototypes)                                 # [(name, score), ...], best first

The encoder is the only place that imports sentence-transformers (and so torch). It is loaded on the first call of load_encoder() in the process, from GROUNDING_CFG["model_dir"], offline,
on the CPU; a later call reuses it. If the package is not installed, load_encoder() raises ImportError and grounding skips layer 2 (the log says so).

The encoder sees only words: the phrase and the names and words of the objects. It never reads simulator truth. The synonym list is OBJECT_SYNONYMS in src/task_config.py.

Contents:
    load_encoder, encode, normalize_phrase, build_prototypes, rank, owner_of.
"""

import os
import re
from pathlib import Path

import numpy as np

from src.task_config import GROUNDING_CFG, OBJECT_SYNONYMS

PROJECT_ROOT = Path(__file__).resolve().parent.parent
_ENCODER = {}
_ARTICLES = {"the", "a", "an"}


def load_encoder(model_dir=None):
    """Loads the pinned encoder once per process.

    Args:
        model_dir (str or Path or None): The model folder. Defaults to GROUNDING_CFG["model_dir"], relative to the project root.

    Returns:
        SentenceTransformer: The encoder, on the CPU.

    Raises:
        ImportError: If sentence-transformers is not installed (the caller then skips layer 2).
        FileNotFoundError: If the model folder is missing.
    """
    if "model" in _ENCODER and model_dir is None:
        return _ENCODER["model"]
    os.environ.setdefault("HF_HUB_OFFLINE", "1")          # the model is read from disk; nothing is downloaded
    os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
    from sentence_transformers import SentenceTransformer  # noqa: E402  (imported here, so the sim does not need torch unless layer 2 runs)
    path = PROJECT_ROOT / (model_dir or GROUNDING_CFG["model_dir"])
    if not path.is_dir():
        raise FileNotFoundError(f"the encoder folder is missing: {path}")
    model = SentenceTransformer(str(path), device="cpu")
    if model_dir is None:
        _ENCODER["model"] = model
    return model


def encode(texts):
    """Encodes texts to unit vectors.

    Args:
        texts (list of str): The texts.

    Returns:
        numpy.ndarray: (len(texts), dim), each row of length 1.
    """
    return load_encoder().encode(list(texts), convert_to_numpy=True, normalize_embeddings=True, batch_size=32)


def normalize_phrase(text):
    """Lower case, the articles "the", "a" and "an" removed, the words joined by one space.

    Args:
        text (str): For example "The flask".

    Returns:
        str: "flask".
    """
    return " ".join(w for w in re.findall(r"[a-z0-9]+", text.lower()) if w not in _ARTICLES)


def build_prototypes(names):
    """Builds one prototype per object name.

    The prototype of an object is the mean of the unit vectors of its name (underscores read as spaces) and of its OBJECT_SYNONYMS words, scaled to length 1. An object with no
    synonyms entry is its name alone.

    Args:
        names (list of str): The objects' names (the world-model ids), in the order they are listed.

    Returns:
        dict: {name: numpy.ndarray} (unit vectors).
    """
    names = list(names)
    texts = []
    for name in names:
        texts.append(name.replace("_", " "))
        texts.extend(OBJECT_SYNONYMS.get(name, []))
    vectors = encode(texts)
    out, at = {}, 0
    for name in names:
        n = 1 + len(OBJECT_SYNONYMS.get(name, []))
        mean = vectors[at:at + n].mean(axis=0)
        out[name] = mean / np.linalg.norm(mean)
        at += n
    return out


def rank(phrase, prototypes):
    """Scores a phrase against every prototype.

    Args:
        phrase (str): The operator's phrase.
        prototypes (dict): {name: unit vector} from build_prototypes().

    Returns:
        list of (str, float): (name, cosine similarity), best first; a tie is ordered by name.
    """
    v = encode([normalize_phrase(phrase)])[0]
    scores = [(name, float(p @ v)) for name, p in prototypes.items()]
    return sorted(scores, key=lambda t: (-t[1], t[0]))


def owner_of(phrase):
    """The object whose OBJECT_SYNONYMS list has the phrase, or None. Used to tag a wrong-kind acceptance in the log.

    Args:
        phrase (str): The operator's phrase.

    Returns:
        str or None: The object's name.
    """
    key = normalize_phrase(phrase)
    for name, words in OBJECT_SYNONYMS.items():
        if key in {normalize_phrase(w) for w in words}:
            return name
    return None
