# models/

Local-only storage for model weights, ONNX policies and checkpoints. Everything in this
directory except this README is gitignored.

Rules:
- Check free disk space (`df -h ~`) before downloading anything here. The disk is nearly full.
- Record the source URL, version/commit and checksum of every model in a note next to it.
- Never commit weights; never store API tokens in this folder.
