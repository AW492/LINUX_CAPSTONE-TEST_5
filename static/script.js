        let lastGesture = -1;
        let currentMode = 'LEARNING'; //edit Saturday

        // Build N datasets with distinct labels
        function makeDatasets(count, labelPrefix) {
            return Array.from({ length: count }, (_, i) => ({
                label: `${labelPrefix} ${i + 1}`,
                data: [],
                borderWidth: 2,
                fill: false
            }));
        }
        const flex_Min = [1550, 1330, 1350, 1295, 1460];
        const flex_Max = [3440, 2920, 3220, 2710, 3150];

        const fingerTops    = [120, 60, 45, 55, 80];
        const fingerHeights = [70, 100, 115, 105, 80];
        const clipXs        = [14, 42, 74, 106, 138];
        const clipWidths    = [26, 26, 26, 26, 22];

        const GESTURE_NAMES = {
            0: "Neutral",
            1: "Flexion",
            2: "Extension",
            3: "Radial Deviation",
            4: "Ulnar Deviation",
            5: "Pronation",
            6: "Supination"
        };

        const GESTURE_FACT = {
        0: "All muscles at resting length. No dominant activation.",
        1: "Activated by the flexor carpi radialis and flexor carpi ulnaris, bending the wrist toward the forearm.",
        2: "Activated by the extensor carpi radialis and extensor carpi ulnaris, raising the back of the hand.",
        3: "Driven by the flexor carpi radialis and extensor carpi radialis, tilting toward the thumb side.",
        4: "Driven by the flexor carpi ulnaris and extensor carpi ulnaris, tilting toward the little finger side.",
        5: "Contraction of the pronator teres and pronator quadratus, rotating the palm to face downward.",
        6: "Activation of the supinator muscle and biceps brachii, rotating the palm to face upward."
        };

        const GESTURE_FACT_IMAGE = {
            0:"/static/images/neutral_pic.PNG",
            1:"/static/images/flexion_pic.PNG",
            2:"/static/images/extension_pic.PNG",
            3:"/static/images/radial_deviation_pic.PNG",
            4:"/static/images/ulnar_pic.PNG",
            5:"/static/images/pronation_pic.PNG",
            6:"/static/images/supination_pic.PNG"
        };

        function mapRange(val, inMin, inMax, outMin, outMax) {
            return (val - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
        }

        function setFinger(i, angle) {
            const pct   = Math.min(1, Math.max(0, angle / 180));
            const h     = fingerHeights[i];
            const fillH = pct * h;
            const fillY = fingerTops[i] + h - fillH;
            const cr    = document.getElementById('cr' + i);
            cr.setAttribute('y', fillY);
            cr.setAttribute('height', fillH + 10);
            //document.getElementById('deg' + i).textContent = Math.round(angle) + '°';
        }

        //CHART SECTION PART
        const chart_flex = new Chart(document.getElementById('flexChart'), {
            type: 'line',
            data: { labels: [], datasets: [
                {label: 'Thumb', data: [], border: 2, fill: false},
                {label: 'Index', data: [], border: 2, fill: false},
                {label: 'Middle', data: [], border: 2, fill: false},
                {label: 'Ring', data: [], border: 2, fill: false},
                {label: 'Pinky', data: [], border: 2, fill: false},
            ]},
            options: {
                animation: false,
                scales: {
                    x: {
                        ticks: {
                            maxTicksLimit: 10
                        }
                    }
                }
            }
        });

        const chart_imu = new Chart(document.getElementById('imuChart'), {
            type: 'line',
            data: { labels: [], datasets:[
                {label: 'Pitch', data:[], borderWidth: 2, fill: false},
                {label: 'Roll', data:[], borderWidth: 2, fill: false},
                {label: 'Yaw', data:[], borderWidth: 2, fill: false},
                ]
            }, 
            options: {
                animation: false, 
                scales: {
                    x: {
                        ticks: {
                            maxTicksLimit: 10
                        }
                    }
                }
            }
        });

        function updateMode(mode) {
            currentMode = mode; //edit Saturday
            console.log("updateMode called with:", mode);
            const learning = document.getElementById('learning_mode');
            const demo = document.getElementById('demo_mode');

            if (mode === 'LEARNING') {
                learning.style.opacity = '1';
                learning.style.pointerEvents = 'auto';
                learning.style.border = '2px solid #4A90D9';
                demo.style.opacity = '0.4';
                demo.style.pointerEvents = 'none';
                demo.style.border = '2px solid #ccc';
                document.getElementById('demo_status').textContent = 'Not yet activated. Press button or input serial monitor command';

                //Monday edit 
                document.querySelectorAll('.demo_mod_btn').forEach(btn => {
                    btn.style.opacity = '1';
                    btn.style.pointerEvents = 'auto';
                });
                //Monday edit 
            } else {
                demo.style.opacity = '1';
                demo.style.pointerEvents = 'auto';
                demo.style.border = '2px solid #4A90D9';
                learning.style.opacity = '0.4';
                learning.style.pointerEvents = 'none';
                learning.style.border = '2px solid #ccc';
                document.getElementById('demo_status').textContent = 'Demo Mode active.';
            }
        }

    async function changeMode(mode){
            updateMode(mode);
            const L_btn = document.getElementById('learning_mode_btn');
            const D_btn = document.getElementById('demo_mode_btn');
            if(mode === 'LEARNING'){
                L_btn.style.background ='#4A90D9';
                L_btn.style.borderColor = '#4A90D9';
                L_btn.style.color = 'white';
                D_btn.style.background = 'white';
                D_btn.style.borderColor = '#ccc';
                D_btn.style.color = "#555";
            }else{
                D_btn.style.background ='#4A90D9';
                D_btn.style.borderColor = '#4A90D9';
                D_btn.style.color = 'white';
                L_btn.style.background = 'white';
                L_btn.style.borderColor = '#ccc';
                L_btn.style.color = "#555";
            }

            try{
                const response = await fetch('/mode', {
                    method: 'POST',
                    headers: {
                        'Content-Type': 'application/json'
                    },
                    body: JSON.stringify({arm_mode: mode})
                });

                if(response.ok){
                    console.log("Arm Mode activated: " + mode);
                }else {
                    console.error("Failed to activate mode");
                }
            } catch (err){
                console.error("Error activating mode:", err);
            }
        }

        async function sendDemoModeCommand(movement) {
            try{
                const response = await fetch('/demo_command', {
                    method: 'POST',
                    headers: {
                        'Content-Type': 'application/json'
                    },
                    body: JSON.stringify({demo_move: movement})
                });

                if(response.ok){
                    console.log("Demo Mode Command sent:");
                    
                    //Monday edit 
                    if (movement === 'openHand'){
                        //button restoration after dimming 
                        document.querySelectorAll('.demo_mod_btn').forEach(btn => {
                            btn.style.opacity = '1';
                            btn.style.pointerEvents = 'auto';
                        });
                        return;
                    }
                    document.querySelectorAll('.demo_mod_btn').forEach(btn => {
                        btn.style.opacity = '0.4';
                        btn.style.pointerEvents = 'none';
                    });

                    const openHand_button = document.querySelector('.demo_mod_btn[data-move="openHand"]');
                    openHand_button.style.opacity = 1;
                    openHand_button.style.pointerEvents = 'auto';
                    // Monday edit 

                }else {
                    console.error("Failed to send command");
                }
            } catch (err){
                console.error("Error sending:", err);
            }
            
        }

        //WEB SOCKET PART

        const socket = new WebSocket("ws://" + window.location.host + "/ws");

        let timer_calib = null;

        socket.onmessage = function(event) {
            const data = JSON.parse(event.data);
            //console.log("Gesture:", data.gesture);
            //console.log("Raw message:", event.data);
            console.log("Received: ", data);

            //let timer_calib = null;

            if(data.calib_rating) {
                document.getElementById('calibration_block').style.display = 'block';
                document.getElementById('calib_clock').textContent = data.calib_clock;

                if(timer_calib) clearTimeout(timer_calib);

                timer_calib = setTimeout(() => {
                    document.getElementById('calibration_block').style.display = 'none';
                    timer_calib = null;
                }, (data.calib_clock + 1) * 1000);
            }
            //else{
                //document.getElementById('calibration_block').style.display = 'none';
            //}

            if(data.mode && !data.flex_adc){
                updateMode(data.mode);
                const L_btn = document.getElementById('learning_mode_btn');
                const D_btn = document.getElementById('demo_mode_btn');
                if(data.mode === 'LEARNING'){
                    L_btn.style.background ='#4A90D9';
                    L_btn.style.borderColor = '#4A90D9';
                    L_btn.style.color = 'white';
                    D_btn.style.background = 'white';
                    D_btn.style.borderColor = '#ccc';
                    D_btn.style.color = "#555";
                }else{
                    D_btn.style.background ='#4A90D9';
                    D_btn.style.borderColor = '#4A90D9';
                    D_btn.style.color = 'white';
                    L_btn.style.background = 'white';
                    L_btn.style.borderColor = '#ccc';
                    L_btn.style.color = "#555";
                }
                return;
            }

            if(data.demo_move && !data.flex_adc){
                document.querySelectorAll('.demo_mod_btn').forEach(btn => {
                    btn.classList.toggle('active', btn.dataset.move === data.demo_move);
                });
                document.getElementById('active_move').textContent = `Active move: ${data.demo_move.replace('_', ' ')}`;
                return;
            }

                        // Gesture change detection
            if (data.gesture !== lastGesture) {
                lastGesture = data.gesture;

                const name = GESTURE_NAMES[data.gesture] ?? "Unknown";
                const fact = GESTURE_FACT[data.gesture] ?? "";
                const gesture_pic = document.getElementById('gesture_fact_pic');


                // Update text on screen
                document.getElementById('gesture_name').textContent = name;
                document.getElementById('gesture_fact').textContent = fact;

                gesture_pic.src = GESTURE_FACT_IMAGE[data.gesture];
                gesture_pic.style.display = 'block';

                // Speak the gesture name
                speechSynthesis.cancel();  //edit Saturday
                const utterance = new SpeechSynthesisUtterance(name);
                utterance.rate = 0.9;
                utterance.pitch = 1;
                speechSynthesis.speak(utterance);
            }

            if (currentMode === 'LEARNING'){
                    //live updating of palm
                [data.flex_adc[0], data.flex_adc[2]] = [data.flex_adc[2],data.flex_adc[0]];

                for(let i = 0; i < 5; i++){
                    const angle = mapRange(data.flex_adc[i], flex_Min[i], flex_Max[i], 0, 180);
                    setFinger(i, angle);

                }

                const now = new Date();
                const timestamp = now.getHours().toString().padStart(2,'0') + ':' +
                    now.getMinutes().toString().padStart(2,'0') + ':' +
                    now.getSeconds().toString().padStart(2,'0') + '.' +
                    now.getMilliseconds().toString().padStart(3,'0');
        
                   // -- Flex chart --
            chart_flex.data.labels.push(timestamp);
            for (let i = 0; i < 5; i++) {
                chart_flex.data.datasets[i].data.push(data.flex_adc[i]);
            }
            if (chart_flex.data.labels.length > 50) {
                chart_flex.data.labels.shift();
                chart_flex.data.datasets.forEach(ds => ds.data.shift());
            }
            chart_flex.update();

            // -- IMU chart --
            chart_imu.data.labels.push(timestamp);
            for (let i = 0; i < 3; i++) {
                chart_imu.data.datasets[i].data.push(data.servo_wrist_ang[i]); 
            }
            if (chart_imu.data.labels.length > 50) {
                chart_imu.data.labels.shift();
                chart_imu.data.datasets.forEach(ds => ds.data.shift());
            }
            chart_imu.update();
            }
            
            

        };