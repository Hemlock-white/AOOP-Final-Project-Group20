"""Main script of IL stage 2 (training).

    python -m ml.train_bc --train data/demos_train.npz --val data/demos_val.npz

Loop: load npz -> tensors -> for epoch: shuffle, minibatch, cross-entropy
with class weights (morph is rare, ~2-5 %), Adam -> every epoch run
evaluate.rollout_success on the VAL maps (closed loop, not accuracy) ->
keep the best checkpoint in checkpoints/bc_best.pt.
Test maps are never touched here.
"""

import argparse


def class_weights(actions, n_actions=5):
    """Inverse-frequency weights, clipped to <= 10."""
    raise NotImplementedError


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--train", default="data/demos_train.npz")
    parser.add_argument("--val", default="data/demos_val.npz")
    parser.add_argument("--epochs", type=int, default=30)
    parser.add_argument("--lr", type=float, default=1e-3)
    args = parser.parse_args()
    raise NotImplementedError


if __name__ == "__main__":
    main()
