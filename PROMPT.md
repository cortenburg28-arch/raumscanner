# Prompt: LiDAR-Raumscanner fürs iPhone

> Diesen Text komplett in einen neuen Claude-Code-Chat in diesem Ordner kopieren.

---

Bau mir eine iPhone-App, mit der ich Räume per LiDAR scanne und daraus einen 3D-Plan und einen 2D-Grundriss mit Maßen bekomme.

## Rahmen
- Gerät: iPhone mit LiDAR (12 Pro oder neuer, Pro-Modelle), iOS 17+.
- Sprache/UI: Swift + SwiftUI, Xcode-Projekt in diesem Ordner.
- Scannen mit Apples **RoomPlan**-Framework (`RoomCaptureView`, `RoomCaptureSession`, `CapturedRoom`), nicht selbst mit ARKit-Punktwolken bauen. RoomPlan erkennt Wände, Türen, Fenster, Öffnungen und Möbel schon fertig.
- Keine Fremdbibliotheken, keine Cloud, kein Konto. Alles bleibt auf dem Gerät.

## Was die App können soll (erste Version)
1. **Startseite:** Liste meiner gespeicherten Scans (Name, Datum, Fläche in m²) und ein Knopf „Neuer Scan“.
2. **Scannen:** `RoomCaptureView` im Vollbild mit Apples Live-Anleitung. Knopf „Fertig“ beendet den Scan, „Abbrechen“ verwirft ihn.
3. **Ergebnis-Ansicht:**
   - 3D-Modell ansehen (USDZ in `SceneKit`/`QuickLook`, drehbar).
   - 2D-Grundriss von oben: Wände als Linien, Türen/Fenster markiert, Länge jeder Wand in Metern daneben, Gesamtfläche des Bodens.
   - Raum benennen und speichern.
4. **Export** über das normale Teilen-Menü: `.usdz` (3D, öffnet in Blender), `.json` (Rohdaten von `CapturedRoom`) und der Grundriss als `.pdf` oder `.png`.
5. **Mehrere Räume** (z. B. ganze Wohnung): nacheinander scannen und mit `StructureBuilder` zu einem Gesamtmodell zusammenfügen.

## Wichtige Details
- Beim Start `RoomCaptureSession.isSupported` prüfen; ohne LiDAR eine klare Meldung zeigen statt abzustürzen.
- `NSCameraUsageDescription` in der Info.plist mit deutschem Text.
- Scans im App-Ordner (`Documents/`) als USDZ + JSON speichern, damit sie einen Neustart überleben.
- Grundriss-Berechnung: Wände aus `CapturedRoom.walls` nehmen (`dimensions` + `transform`), auf die Bodenebene (x/z) projizieren. Diese Funktion bekommt einen kleinen Unit-Test mit einem erfundenen rechteckigen Raum (4 × 3 m → 12 m², vier Wände mit den richtigen Längen).
- Maße in Metern mit zwei Nachkommastellen.

## Bewusst weglassen (erst später)
- Texturen/Fotos auf den Wänden, Punktwolken, Möbel bearbeiten, Cloud-Sync, Android.

## Ablauf
1. Erst kurz den Plan zeigen (Dateien, Ansichten), dann bauen.
2. Projekt so anlegen, dass ich es in Xcode öffne und mit meinem Apple-Konto aufs iPhone spiele. Sag mir genau, welche Schritte ich in Xcode selbst machen muss (Team/Signing auswählen, iPhone anschließen).
3. Hinweis: Der Simulator hat kein LiDAR — Scannen geht nur auf dem echten iPhone. Alles andere (Liste, Grundriss aus gespeicherter JSON) soll auch im Simulator testbar sein.
4. Am Ende: kurze Anleitung, wie ich einen Raum gut scanne (langsam gehen, Wände abfahren, Licht an).
