"""Trainiert die YOLO-Klassifikation mit Bildern aus mein_datensatz."""
import os
import shutil
from pathlib import Path
from ultralytics import YOLO

PROJEKT = Path(__file__).resolve().parent
DATENSATZ = PROJEKT / "mein_datensatz"
ORIGINAL = PROJEKT / "muell_classification.pt"
TRAINIERT = PROJEKT / "modelle" / "muell_classification_trainiert.pt"
KLASSEN = ["cardboard", "glass", "metal", "paper", "plastic"]
ENDUNGEN = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def pruefe_trainingsbilder():
    print("\nPruefe Trainingsbilder...\n", flush=True)
    bereit = True
    for klasse in KLASSEN:
        counts = {}
        for split in ("train", "val"):
            ordner = DATENSATZ / split / klasse
            counts[split] = (sum(p.is_file() and p.suffix.lower() in ENDUNGEN
                                 for p in ordner.iterdir()) if ordner.is_dir() else 0)
        print(f"{klasse}: {counts['train']} Training / {counts['val']} Validierung", flush=True)
        if counts["train"] < 5 or counts["val"] < 1:
            bereit = False
    return bereit


def trainiere_modell():
    if not pruefe_trainingsbilder():
        print("\nNoch zu wenige Trainingsbilder!", flush=True)
        print("Mindestens 5 Trainingsbilder und 1 Validierungsbild pro Klasse benoetigt.", flush=True)
        raise SystemExit(2)

    # Ein weiteres Training baut auf dem vorherigen trainierten Modell auf.
    ausgangsmodell = TRAINIERT if TRAINIERT.is_file() else ORIGINAL
    print(f"\nTrainingsgrundlage: {ausgangsmodell}", flush=True)
    modell = YOLO(str(ausgangsmodell))
    if modell.task != "classify":
        raise ValueError("Das ausgewaehlte Modell ist kein Klassifikationsmodell!")

    modell.train(
        data=str(DATENSATZ), epochs=20, imgsz=224, batch=8, workers=0,
        project=str(PROJEKT / "training_ergebnisse"),
        name="klassifikation", exist_ok=False,
    )
    bestes_modell = Path(modell.trainer.best)
    if not bestes_modell.is_file():
        raise FileNotFoundError(f"Trainiertes Modell nicht gefunden: {bestes_modell}")

    TRAINIERT.parent.mkdir(parents=True, exist_ok=True)
    temporaer = TRAINIERT.with_name("muell_classification_trainiert.tmp.pt")
    shutil.copy2(bestes_modell, temporaer)
    os.replace(temporaer, TRAINIERT)
    print(f"\nTraining erfolgreich abgeschlossen. Neues Modell: {TRAINIERT}", flush=True)
    return str(TRAINIERT)


if __name__ == "__main__":
    trainiere_modell()
