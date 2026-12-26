#!/bin/sh
# Creates the logos, package icons and screenshots for the Microsoft Store.
# Usage: make.sh [build folder]   Without a build folder, the screenshots are not taken again.
# Needs rsvg-convert (brew install librsvg) and magick (brew install imagemagick).
set -e
cd "$(dirname "$0")"
ICONS=../../../src/images/icons
T=$(mktemp -d)
mkdir -p Assets logos screenshots
rm -f Assets/*.png logos/*.png

# icon without the margin of the macOS version; the simpler drawing for small sizes
icon() {  # pixels, file
	if [ "$1" -le 32 ]; then src=$ICONS/icon-small.svg; box="64 64 896 896"; else src=$ICONS/icon.svg; box="100 100 824 824"; fi
	sed "s/viewBox=\"0 0 1024 1024\"/viewBox=\"$box\"/" "$src" | rsvg-convert -w "$1" -h "$1" -o "$2"
}
# icon centered on a transparent tile
tile() {  # name, width, height, icon size (all at 100 %)
	for scale in 100 125 150 200 400; do
		w=$(( ($2 * scale + 50) / 100 )); h=$(( ($3 * scale + 50) / 100 )); i=$(( $4 * scale / 100 ))
		icon $i "$T/i.png"
		magick -size ${w}x${h} xc:none "$T/i.png" -gravity center -composite -strip "PNG32:Assets/$1.scale-$scale.png"
	done
}
tile StoreLogo 50 50 50
tile Square44x44Logo 44 44 44
tile Square71x71Logo 71 71 48
tile Square150x150Logo 150 150 96
tile Square310x310Logo 310 310 180
tile Wide310x150Logo 310 150 96
for s in 16 20 24 30 32 36 40 48 60 64 72 80 96 256; do
	icon $s "Assets/Square44x44Logo.targetsize-$s.png"
	cp "Assets/Square44x44Logo.targetsize-$s.png" "Assets/Square44x44Logo.targetsize-${s}_altform-unplated.png"
	cp "Assets/Square44x44Logo.targetsize-$s.png" "Assets/Square44x44Logo.targetsize-${s}_altform-lightunplated.png"
done

# listing logos
icon 300 logos/app-tile-300x300.png
rsvg-convert -w 1500 $ICONS/logo-dark.svg -o "$T/logo.png"
icon 1100 "$T/big.png"
word() { magick "$T/logo.png" -crop 1205x297+295+0 +repage -trim +repage -resize "$1x" "$T/word.png"; }
word 1240
magick -size 1440x2160 gradient:'#22304f'-'#0d1422' \( "$T/big.png" -resize 860x860 \) -gravity north -geometry +0+330 -composite \
	"$T/word.png" -gravity north -geometry +0+1290 -composite -strip logos/poster-1440x2160.png
word 1500
magick -size 2160x2160 gradient:'#22304f'-'#0d1422' "$T/big.png" -gravity north -geometry +0+330 -composite \
	"$T/word.png" -gravity north -geometry +0+1520 -composite -strip logos/box-art-2160x2160.png
# wide picture, which must not contain text: a row of lights whose beams are a spectrum
python3 - > "$T/hero.svg" <<'P'
import math
o=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 3840 2160"><defs><linearGradient id="g" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#2b3a5c"/><stop offset="1" stop-color="#0d1422"/></linearGradient><linearGradient id="b" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#ffb020" stop-opacity=".38"/><stop offset="1" stop-color="#5b6f9b" stop-opacity=".05"/></linearGradient></defs><rect width="3840" height="2160" fill="url(#g)"/>','<rect y="214" width="3840" height="26" fill="#5b6f9b"/>']
for i in range(5):
    x=480+i*720
    o.append(f'<path d="M{x-95} 560 H{x+95} L{x+390} 2160 H{x-390} Z" fill="url(#b)"/>')
for i in range(48):
    h=140+760*abs(math.sin(i*.55)*math.cos(i*.21+.4))**1.1*(1-.35*i/48)
    o.append(f'<rect x="{44+i*78:.0f}" y="{2080-h:.0f}" width="50" height="{h:.0f}" rx="25" fill="#fff" opacity=".92"/>')
for i in range(5):
    x=480+i*720
    o.append(f'<path d="M{x-160} 450 V290 Q{x-160} 240 {x-110} 240 H{x+110} Q{x+160} 240 {x+160} 290 V450" fill="none" stroke="#5b6f9b" stroke-width="34" stroke-linecap="round"/><path d="M{x-76} 300 H{x+76} Q{x+100} 300 {x+104} 324 L{x+120} 510 H{x-120} L{x-104} 324 Q{x-100} 300 {x-76} 300 Z" fill="#ffb020"/><rect x="{x-146}" y="496" width="292" height="62" rx="22" fill="#ffb020"/>')
print(''.join(o)+'</svg>')
P
rsvg-convert -w 3840 "$T/hero.svg" -o logos/hero-3840x2160.png

# real screenshots of the app, with generated music as input
if [ -n "$1" ]; then
	cmake --build "$1" --target screenshots
	rm -f screenshots/*.png
	QT_QPA_PLATFORM=offscreen QT_QUICK_BACKEND=software QT_SCALE_FACTOR=2 "$1/tests/screenshots" screenshots
	magick screenshots/5-details.png -resize 1440x -strip ../../../doc/screenshot_main_window.png
fi
rm -r "$T"
