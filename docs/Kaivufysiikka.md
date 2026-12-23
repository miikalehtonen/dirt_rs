# Dirt RS · vapaa maansiirto

[Käynnistysohje ja näppäimet](../PELIOHJE.txt)  ·  [Testaus ja suorituskyky](#todennus)

Uusi maailma alkaa jalan. Kävele koneen viereen, paina F ja avaa tarvittaessa F1. Molemmat koneet voi jättää mihin tahansa ja niiden välillä voi kulkea jalan. H kertoo etäisyyden ja suunnan. Mitään urakkaa ei tarvitse valita. Peliin aiemmin lisätyt tehtävät, maksut, purkupaikat, paalut ja automaattiset kaivuliikkeet on poistettu.

## Mitä vertailuaineistosta voi päätellä

[Dirt Townin Steam-kuvaus](https://store.steampowered.com/app/5275590/Dirt_Town/) kertoo maansiirrosta, teiden rakentamisesta ja koneista. [Kehittäjän tiedotteissa](https://steamcommunity.com/app/5275590/allnews/) kuvataan hydrauliikan jakautumista usean toiminnon kesken sekä syvän vedon keventämistä. Kaivukoneen ja puskukoneen näppäinjako pohjautuu [julkaistuun ohjausoppaaseen](https://allthings.how/dirt-town-controls/).

| Videon havainto | Vastaava tarkistus Dirt RS:n mallissa |
| --- | --- |
| [Ohjaamokuva, 0.41](https://www.youtube.com/watch?v=hbJvvUFGeuc&t=41s). Kauhan edessä liikkuu maavalli ja osa aineksesta karkaa sivulle. | Testissä terä irrottaa maata ennen kuin ensimmäinen kokkare päätyy kauhaan. |
| [Kallistettu kauha, 0.02](https://www.youtube.com/watch?v=_bppaNNUl8I&t=2s). Pieni kuorma jää nurkkaan. | Kahdeksalla vierekkäisellä kaistalla on omat kuormansa ja purkurajansa. |
| [Viisto leikkaus, 0.25](https://www.youtube.com/watch?v=_bppaNNUl8I&t=25s). Yksi kulma koskee maata ensin. | Kallistuksen suunnan vaihto siirtää 24,17 litran koeleikkauksen vastakkaiselle reunalle. |
| [Puskukone, 8.45](https://www.youtube.com/watch?v=HZaTyiszT5E&t=525s). Terä siirtää maavallia. | Kone leikkaa kumpua ja siirtää ainesta eteen ja sivuille. |

Alkuperäisen pelin moottorin lähdekoodia ei löytynyt asennuksen luettavista tiedostoista tai tarkistetuista julkisista lähdevarastoista. Esimerkiksi [DirtTownToolkit](https://github.com/Qsage/DirtTownToolkit) on karttatyökalu ja [wanghuan072/dirt-town](https://github.com/wanghuan072/dirt-town) opassivusto. Videolta voi nähdä maan ja kauhan liikkeen, mutta niiden perusteella ei voi osoittaa, mitä laskentamenetelmää alkuperäinen peli käyttää. Alla kuvataan Dirt RS:n oma toteutus.

## Maasto ja tallennus

[Maaston laskentaruudukossa](../src/terrain.rs) on 321 × 321 pistettä 12,5 cm välein. Tarkan laskennan alue on aina 40 × 40 m. [Ruudukko](../src/regions.rs) siirtyy kahdeksan metrin askelin kävelijän tai ajettavan koneen mukana. Uutta reunaa lasketaan jo ennen siirtymistä. Jokainen muutettu maapiste kuuluu joko aktiiviseen ruudukkoon tai sen ulkopuoliseen arkistoon. Palatessa muutos korvaa maaston alkuperäisen arvon.

[Kaukomaisema](../src/vista.rs) lukee samoja koordinaatteja harvemmin. Kapeat urat erottuvat vasta läheltä. Puut syntyvät aina samoihin paikkoihin. Tyvi seuraa kaivettua maanpintaa, ja lisätty täyttömaa peittää rungon alaosaa. Puskukoneen terä, telakoneen runko tai kaivinkone voivat kaataa puun. [Kaatuva puu](../src/forest.rs) kiertyy tyvestään, kunnes kapeneva runko kohtaa maaston. Terä voi siirtää jo kaatunutta runkoa. Tyven siirtymä on rajattu 12 metriin puun alkuperäisestä paikasta. Oksille ei lasketa erillisiä törmäyksiä. Runko ei pyöri pituusakselinsa ympäri. Lähikuvan lehvästö piirretään molemmilta puolilta. Kamera voi häivyttää vain näkymän keskellä olevaa lehvästöä.

[Tallennus](../src/save.rs) kirjoittaa muuttuneet korkeudet, kallion, tiivistymisen, koneiden asennot, kuljettajan sijainnin, puiden kaatumiskulmat, suunnat, kulmanopeudet ja siirtymät sekä kauhan kuormakaistat. Se laskee jo ilmassa olevan aineksen laskeutumisen loppuun erillisessä kopiossa. Peli tarkistaa tallenteen sisällön ladatessa. Uusi tiedosto on `%LOCALAPPDATA%\Dirt RS\maailma.sav`. Aiemman version `tyomaa.sav` jää koskematta.

## Miten maa liikkuu

1. [Kaivuri](../src/game.rs) päivittyy 60 kertaa sekunnissa. Puomi, varsi, kauha ja ylävaunu jakavat käytettävissä olevan virtauksen. Syvä kosketus ja kuorma hidastavat liikettä. Kauhan sulkeminen kiertää hampaita nivelen ympäri.
2. [Leikkaus](../src/earth.rs) käyttää näkyvän 1,24 metrin terän edellistä ja uutta asentoa. Paikallaan pidetty kauha ei leikkaa. Liike, paikallinen korkeus, materiaalin vastus ja kallion pinta rajaavat irtoavan tilavuuden.
3. Maasta poistettu tilavuus siirtyy kokkareisiin. Niihin vaikuttavat painovoima, kitka ja törmäykset. Kokkare voi osua kauhan suuaukkoon, jäädä terän eteen tai karata sivulle. Kauhaan mahtuu 1,10 m³. Purkautuminen riippuu asennosta ja kaistojen täytöstä, ja se jatkuu myös kuljettajan poistuttua. [Näkyvä kuorma](../src/details.rs) seuraa kaistojen tilavuutta.
4. [Puskukoneen leikkaus](../src/grading.rs) mittaa terän liikkeen 24 osassa. Käännöksessä terän päät voivat siirtää maata eri suuntiin. Työnnetty maa irtoaa, liikkuu ja laskeutuu samaan maailmaan. Kellunta seuraa maan korkeutta terän keskellä.
5. [OpenCL-ydin](../src/soil.cl) käsittelee maaston valumista 30 hertsin päivityssyklissä. Vapaan maa-aineksen, tiivistyneen pinnan ja kallion käyttäytyminen eroaa toisistaan. Ohjelma käyttää GPU:n OpenCL 1.2 -rajapintaa. Piirto käyttää OpenGL 4.3:a ja GLSL-varjostimia.

Korkeuskentässä on vain yksi maanpinta kussakin kohdassa. Tunnelit, veden virtaus, maalajien täydellinen kulkeutuminen sekä koneiden koko massajakauman ja kaatumisen simulointi puuttuvat. Vastuksia ei ole kalibroitu mittauksin todelliseen maalajiin tai koneeseen. Malli on tarkoitettu pelaamiseen.

## Telat ja pehmeä maa

[Voimansiirto](../src/mobility.rs) laskee koneen etenemisen sekä telaketjujen nopeudet erikseen. Moottorin kiihtyvyysrajat ovat puskukoneelle 1,12 m/s² ja kaivurille 0,73 m/s². Molemmat jarruttavat ennen suunnanvaihtoa. Vetoa rajoittavat kuorma, mäki ja kuudesta telapisteestä mitattu maan kantavuus. Ääni ja telakenkien liike seuraavat ketjujen nopeutta.

[Telakosketuksessa](../src/terrain.rs) maan painuminen riippuu pintapaineesta ja vaikutusajasta. Telakenkien liukumatka ja käännöksen sivuluisu siirtävät maata uran reunoille. Kallio pysäyttää leikkauksen. Kuormituksen ja luiston erottelun taustalla ovat [mallitelojen maaperäkokeet](https://www.mdpi.com/2076-3417/10/9/3175). Kertoimet on valittu peliä varten.

| Hallittu ajokoe | Uran syvyys telan keskellä |
| --- | ---: |
| Hidas ylitys pehmeällä maalla, 0,65 m/s | 8,34 cm |
| Nopea ylitys pehmeällä maalla, 2,70 m/s | 6,22 cm |
| Hidas ylitys kovalla maalla, 0,65 m/s | 1,16 cm |
| Pehmeä maa, kone kiinni esteessä ja telat sutivat 1 s | 8,55 cm |
| Sama koe 4 s kohdalla | 20,15 cm |

Kolmessa ylityksessä käytettiin samaa telan ja koneen nopeutta. Sutimistestissä koneen terää vastassa oli kallio. Runko painui 8,07 cm ja telat kulkivat 3,129 m koneen etenemättä. Paikallinen urasyvyys ja koko koneen vajoaminen eroavat toisistaan, koska telasto tukeutuu pidemmälle matkalle.

[Maaston varjostin](../src/world.frag) lukee soran ja mullan korkeus- ja varjostustiedot [yhdestä kartasta](../tools/ground_relief.ps1). Läheltä katsottuna pinnan kuviot siirtyvät katselukulman mukaan ja koholla olevat rakeet peittävät alempaa kerrosta. Lisäefekti vaimenee välillä 6–15 metriä. Uusia maastokolmioita ei tarvita. [Lähikuva maasta](Maa.png) ja [telastosta](Tela.png) on otettu pelin omalla piirtimellä.

## Koneiden mittakaava ja pinnat

[Kaivurin mallissa](../src/machine.rs) puomi on 5,65 m ja varsi 2,92 m. Vertailukelpoinen todellinen kone on [Cat 320](https://www.cat.com/en_US/products/new/equipment/excavators/medium-excavators/126532.html), jonka Reach-varustuksessa vastaavat mitat ovat 5,70 ja 2,90 m. [Puskukoneessa](../src/dozer.rs) on 3,96 m leveä kuuteen suuntaan liikkuva terä. Esimerkiksi [Komatsu D61PX-23:n PAT-terä](https://www.komatsu.eu/Assets/GetBrochureByProductName.aspx?id=D61EX%2FPX-23&langID=en#page=19) on 3,86 m leveä. Nämä ovat mittavertailuja. Kummallakin Dirt RS:n koneella on oma geometria, eikä Dirt Townin koneiden tarkkaa mallia ole varmennettu.

[Materiaalivarjostin](../src/machine.frag) käsittelee maalin, kiillotetun teräksen, kumit, lasit, telat ja valot erikseen. Pöly, naarmut ja öljy muuttavat kiiltoa ja karheutta. Ympäristöheijastus tulee pelin työmaalta. Testeissä kaivurin runko ja työlaitteet telastoineen käyttivät 65 296 kolmiota. Puskukoneen omat osat käyttivät 18 124 kolmiota ja lisäksi yhteistä telastoa.

[Ulkokamera](../src/render.rs) tarkistaa maaston korkeuden kameran ja tarkennuspisteen välillä. Jos välissä on rinne, näkökulma nousee. Oksat häivytetään kameran ja kohteen välistä vain ulkonäkymässä. Jalan ja ohjaamossa kasvillisuus näkyy normaalisti.

## Puskukoneen edestakainen koeajo

[Case 750M:n työvideolla](https://www.youtube.com/watch?v=2mX00tAdI84&t=126s) erottuvat terän kulma ja jo tasattu ajolinja. [Caterpillar D8H:n työnnössä](https://www.youtube.com/watch?v=JiSdwzsCAnU&t=1215s) kuorma nousee terää vasten ja irtoaa vallin etuluiskaan sekä sivuille. Videoita käytettiin liikkeen laadulliseen vertailuun. Niistä ei mitattu koneiden vetovoimaa.

Aiempi malli liikutti myös terästä erillään olevaa kumparetta. Se saattoi siirtää osan kuormasta suoraan terän keskeltä reunalle. Lisäksi kone saattoi peruuttaa niin, että terän takaosa upposi vanhaan penkkaan. Pysähdyksissä maa pääsi kiertämään suoraan terän takapuolelle päätylevyjen läpi.

- [Leikkuureuna](../src/grading.rs) irrottaa maata kosketuksesta. Terä syöttää aineksen välittömästi edessään olevaan kerrokseen ja vieriviin paakkuihin. Paakut saavat liike-energiaa terän luona ja liukuvat sen jälkeen painovoiman ja kitkan vaikutuksesta. [Valumislaskenta](../src/soil.cl) ottaa huomioon terän päätylevyt, alapuolisen raon ja ylivuodon. Paakkujen tilavuus vähennetään maasta.
- [Vetovastus](../src/mobility.rs) riippuu koskettavasta leveydestä, syvyydestä, maan lujuudesta, vallin koosta, liikkuvista paakuista ja mäestä. Vetovoiman rajaksi on asetettu 145 kN ja laskennalliseksi massaksi 20 tonnia. Nämä ovat simulaation säätöarvoja. Jos veto loppuu, nosta terää nuolella alas ja jatka ohuemmalla leikkauksella.
- [Koeajo](../tools/proof/ajokoe.rs) käyttää tavallisia ajokomentoja ja 60 simulaatioaskelta sekunnissa. Terää ei koeajossa nosteta käsin. Kukin ajo sisältää kolme peruutusta ja kolme työntöä. Ohjaus jarruttaa arvioidun pysähtymismatkan mukaan. Muutettu vastus vaikuttaa etenemiseen, joten vanhan ja uuden ajon päätepisteet eivät aina ole samoja. Peliin tallennetun tilanteen kopiot eivät sisälly lähdepakettiin.

### Mittaukset

Vanha mittari ottaa 17 maanpinnan näytettä 20 cm leikkuureunan takaa ja vertaa niitä terän keskikorkeuteen kaasullisessa eteenpäin ajossa yli 0,1 m/s. Kallistus ja ennen työntöä paikalla ollut maa sisältyvät siihen. Taulukon viimeinen sarake sisältää vain terän jo ylittämät pisteet enintään 1,32 metrin sivuetäisyydeltä terän keskeltä. Siinä verrataan pintaa terän paikalliseen korkeuteen. Molemmat luvut ovat suurimpia positiivisia korkeuseroja.

| Koe | Vanha mittari ennen | Vanha mittari nyt | Jo ylitetty keskiosa nyt |
| --- | ---: | ---: | ---: |
| Koivun vieri | 59,2 cm | 17,0 cm | 8,3 cm |
| Rinne | 42,3 cm | 8,6 cm | 4,1 cm |
| Viimeisin pysäköintipaikka | 19,1 cm | 22,5 cm | 1,6 cm |

Alkuperäinen 59,2 cm:n huippu syntyi suunnanvaihdossa. Mittauspisteen korkeus oli silloin sama kuin työnnön alussa. Terän jo ylittämän keskiosan huippu oli aiemmin 18,0 cm. Koeajossa mitattiin myös pysähdykset, joilla maa jatkaa valumista. Alkuperäisen ajon suurin paikallinen korkeusero oli pysähdykset mukaan lukien 64,2 cm. Korjatussa ajossa samassa paikassa se oli 17,2 cm. Rinteessä vastaava arvo laski 72,1 sentistä 17,9 senttiin. Viimeisessä pysäköintipaikassa vanha mittari kasvoi. Huippukohdassa 14,5 cm selittyi terän kallistuksella ja maa oli 8,0 cm paikallisen reunan yläpuolella. Terä ei ollut vielä ylittänyt pistettä tällä vedolla.

Koivun luona ensimmäinen työntö pysähtyi kuorman kasvaessa noin 1,74 m ennen vanhaa pysähdyspaikkaa. Koeajossa näkyy, miten telat jatkoivat pyörimistä noin 0,86 m/s, vaikka kone seisoi. Pisin yhtenäinen pysähdys yli 0,6 m/s pyörivillä teloilla kesti 213 simulaatioaskelta eli 3,55 s. Puun kaatuminen alkoi peruutuksessa terän osuessa runkoon takapuolellaan. Kaatosuunta määräytyy lähimmän kosketuskohdan normaalista ja koneen sijainnista. Puuta lähestyvä terä voi kaataa sen. Puusta irtoava terä ei vedä sitä mukaansa. Rungon liukuessa kaksi tukikohtaa määräävät sen asennon, ja toteutunut siirtymä rajoittaa kulman muutosta.

Rinteessä kaatuneen puun tyvi siirtyi enimmillään 2,89 m lähtöpaikasta. Ajon lokissa `passes.csv` näkyvät nopeus, laskennallinen vetovastus ja puun asento. Tiedosto `track.csv` seuraa myös keskiosaa 65 cm leikkuureunan takaa. Mittausväli on 1/60 s. Lukemat kuvaavat näitä ajoja. Puiden kaatumisen, muutetun vedon ja erilaisten jarrutusmatkojen vaikutuksia ei voi erottaa toisistaan pelkällä ennen–jälkeen-vertailulla.

Koeajojen videot, raakalokit ja tallennukset ovat paikallisia. Repossa on niiden tuottamiseen tarvittava ohjelmakoodi.

Ajon voi toistaa kääntämällä alla mainitun koepaketin, sijoittamalla ajokoe.exe-tiedoston ja puskukoneessa tehdyn tallennuksen kopion nimellä ennen.sav samaan hakemistoon ja avaamalla ajokoe.exe-tiedoston. Esc keskeyttää. Ohjelma kirjoittaa lokit ja kuvat omaan kansioonsa. Videokomentoa varten kopiot sijoitetaan joko kansioon target/ajokoe/korjattu, target/ajokoe/live tai target/ajokoe/paikka. Aja vastaavasti `python tools/proof/passes.py`, `python tools/proof/passes.py --blade` tai `python tools/proof/passes.py --site`.

## Todennus

Kaikki 77 testiä läpäistiin. Testit tulostavat mittausarvot, kun lisäät testikomentoon valitsimen `--nocapture`.

- Yhden vedon kuorma oli 443,98 litraa. Purkautunut tilavuus oli 443,98 litraa.
- Kaivuri ajettiin ohjaussyötteillä 46,92 metrin päähän. Kaivukohdassa pinta laski 34,1 cm ja kuorma oli 352,5 litraa. Leikkauksen korkeus säilyi alueen latauduttua uudelleen.
- Erillisessä tallennuskokeessa kahteen paikkaan 50 metrin välein jätetyt kasat säilyivät tallennuksen, latauksen ja paluun yli. Testissä siirrettiin aktiivista aluetta neljännesmetrin askelissa.
- Puskukone madalsi kumpua mittauspisteessä 17,9 cm. Telat kulkivat 41,26 m. Tarkan maaston alue siirtyi testireitillä kuusi kertaa.
- Hienosäätöä tarkistettiin myös kokeilla, joissa pelaaja poistui koneesta kesken kippauksen, yritti kävellä jyrkän pudotuksen yli tai kaivoi maata puun alta.

Suorituskykytesti ajettiin RTX 3060:lla tarkkuudella 1920 × 1080. Piilotetussa ikkunassa VSync, ääni, mittarit ja nelinkertainen reunanpehmennys olivat pois. 180 lämmittelyruudun jälkeen mitattiin 1 800 ruutua. Simulaatio eteni 1/60 s ruutua kohti. Piirron valmistumista odotettiin jokaisella kierroksella.

| Mittari | Tulos |
| --- | ---: |
| Keskimääräinen kuvataajuus | 182,0 kuvaa/s |
| Keskimääräinen ruutuaika | 5,50 ms |
| Ruutuaikojen 99. prosenttipiste | 7,74 ms |
| Hitain ruutu | 12,18 ms |
| Yli 16,67 ms kestäneitä ruutuja | 0 / 1 800 |

Peli käyttää normaalisti näytön omaa tarkkuutta ja tahdistusta. Mittauksen tulos koskee vain kuvattua kokoonpanoa ja testireittiä. RX 580:n tavoite on 60 kuvaa/s. Korttia ei ollut käytettävissä. Windows-paketin `Mittaa.cmd` toistaa saman testin koskematta omaan tallennukseen.

## Toistaminen lähdepaketista

Windows x64, Rust MSVC ja C++-koontityökalujen linkkeri tarvitaan kääntämiseen. OpenGL- ja OpenCL-tuki tulevat näytönohjaimen ajurista. Aja lähdehakemistossa PowerShellillä seuraavat komennot.

```powershell
.\cargo.cmd build --release --locked
.\cargo.cmd test --release --locked -- --test-threads=1
.\target\release\dirt_rs.exe
```

Videon tekemiseen tarvitaan lisäksi Python, NumPy ja PyAV. [Tallennin](../tools/proof/main.rs) käyttää samaa simulaatiota ja samoja piirto- ja äänimoduuleja kuin peli. [Testireitti](../src/benchmark.rs) syöttää ohjauskomentoja ja valitsee kuvakulmat vain automaattisissa testeissä ja tallennuksessa. Peliä itse ohjattaessa avustettua kaivujaksoa ei ole.

```powershell
.\cargo.cmd build --manifest-path tools/proof/Cargo.toml --target-dir target --release --locked
python tools/proof/encode.py
```

Tuloksena on `docs/Kaivuu.mp4`, 30 sekuntia jatkuvaa simulaatiota ja stereoääntä. Kaivu näkyy alussa, kippaus noin 5 sekunnin kohdalla, louhinta noin 8 sekunnin kohdalla, siirtyminen jalan noin 10 sekunnin kohdalla ja puskukoneen käyttö 12 sekunnista eteenpäin. Tallenteen kuvataajuus on 30 kuvaa/s.
