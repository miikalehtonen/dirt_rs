# Dirt RS

Dirt RS on Windowsille tehty maansiirtopeli. Voit kaivaa kaivinkoneella, levittää maa-ainesta puskukoneella ja liikkua työmaalla jalan. Maaston muutokset, koneiden sijainnit ja kaatuneet puut säilyvät tallennuksessa.

![Puskukone leikkaa maavallia työmaalla](docs/Maa.png)

## Kääntäminen ja käynnistys

Tarvitset Windows x64:n, Rustin vakaan MSVC-työkaluketjun, Visual Studion C++-koontityökalut ja Windows SDK:n. Näytönohjaimen ajurin pitää tukea OpenGL 4.3:a ja OpenCL 1.2:ta. Cargo hakee kirjastot ensimmäisellä koontikerralla. Tekstuurit ja varjostimet sisältyvät lähdekoodiin.

```powershell
git clone https://github.com/miikalehtonen/dirt_rs.git
Set-Location dirt_rs
.\cargo.cmd build --release --locked
.\target\release\dirt_rs.exe
```

Uudessa maailmassa aloitat jalan. Kävele koneen viereen ja paina **F**. **F1** näyttää ohjeet, **C** vaihtaa kameraa ja **F5** tallentaa. Peli tallentaa maailman tiedostoon `%LOCALAPPDATA%\Dirt RS\maailma.sav`.

[Ohjaimet ja peliohje](PELIOHJE.txt) · [Maaston fysiikka ja mittaukset](docs/Kaivufysiikka.md) · [Kolmansien osapuolten lisenssit](LISENSSIT.txt)

## Testaus

```powershell
.\cargo.cmd test --release --locked -- --test-threads=1
.\target\release\dirt_rs.exe --smoke
.\target\release\dirt_rs.exe --bench
```

Käynnistystesti tarkistaa piirron, ohjauksen ja äänilaitteen. Suorituskykytesti ajaa 1 800 ruutua tarkkuudella 1920 × 1080 ja kirjoittaa tiedostot `benchmark.txt` ja `frames.csv` työkansioon. Kumpikaan testi ei avaa pelaajan tallennusta.

## Rakenne

- [Simulaatio](src/game.rs) päivittää koneet, työvälineet ja maa-aineksen.
- [Maasto](src/terrain.rs) laskee telajäljet ja painumisen. [OpenCL-ydin](src/soil.cl) käsittelee maan valumista.
- [OpenGL-piirto](src/render.rs) yhdistää maaston, kasvillisuuden ja työkoneet.
- [Koeajotyökalut](tools/proof) käyttävät pelin omia simulaatio- ja piirtomoduuleja.
