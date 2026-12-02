// Achtung!! Keine Kommentare innerhalb der Sections
Com:  COM3 500000
//IP: 192.168.4.1

// Kanal Namen
ChannelNames:
	Encoder
	Speed
	angle
	stop_reason

F_SAMPLE: 300

// Y-Scales
Y1Scale: -500 500
Y2Scale: -100 100
BarScale: -500 500

// Graphen ( Kurven )
Graphs:
	Enc   Y1
	Speed  Y1
	angle Y2
	stop_reason   Y1
end