from ultralytics import YOLO

# 1. Carica il tuo modello addestrato
model = YOLO("my_model.pt")

# 2. Esegui la predizione su un'immagine (o una cartella di immagini, o un video)
results = model.predict(
    source="/Palline/IMG_20261119_155056.jpg",  # Puoi mettere anche il percorso di un video .mp4 o di una cartella
    conf=0.5,  # Soglia di confidenza minima (0.5 = 50%). Abbassala a 0.25 se non rileva nulla
    save=True,  # Salva l'immagine con i riquadri disegnati
)

# 3. Mostra il risultato a schermo (opzionale, funziona in locale)
for result in results:
  result.show()  # Apre l'immagine con le bounding box
  print(result.boxes)  # Stampa nel terminale le coordinate e le classi trovate
