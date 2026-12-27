#!/usr/bin/env bash
# Downloads the offline speech-to-text model (Vosk small English, 41 MB) into voice_service/models/.
set -euo pipefail
cd "$(dirname "$0")/../voice_service/models"
[ -d vosk-model ] && { echo "already there: voice_service/models/vosk-model"; exit 0; }
curl -fL -o vosk-small.zip https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip
python3 -c "import zipfile; zipfile.ZipFile('vosk-small.zip').extractall('.')"
rm vosk-small.zip && mv vosk-model-small-en-us-0.15 vosk-model
echo "done: voice_service/models/vosk-model"
