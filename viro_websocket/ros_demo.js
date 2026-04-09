

console.log("Script started running.");
        // Our JavaScript code will go here
        // https://awstesting.d38xcoaagpxshs.amplifyapp.com
        // =============================
        // =============================
        const ros = new ROSLIB.Ros({ url: "ws://localhost:9090" });       // <== network-mode:host | start host TS
        // const ros = new ROSLIB.Ros({ url: "ws://100.64.69.46:9090" }); // <== TS docker ip | netmode:host | stop host TS <=OR= TS docker ip | no netmode | start host TS
        // --------
        // When the Rosbridge server connects, fill the span with id "status" with "successful"
        ros.on("connection", () => {
                document.getElementById("status").innerHTML = "successful";
                console.log('Connected to ROS Bridge.');
                });
        // --------
        // When the Rosbridge server experiences an error, fill the "status" span with the returned error
        ros.on("error", (error) => {
                document.getElementById("status").innerHTML = `errored out (${error})`;
                console.error('Error connecting to ROS Bridge:', error);
                });
        // --------
        // When the Rosbridge server shuts down, fill the "status" span with "closed"
        ros.on("close", () => {
                document.getElementById("status").innerHTML = "closed";
                console.log('Disconnected from ROS Bridge.');
                });
        // =============================
        // =============================
        const my_topic = new ROSLIB.Topic({
                ros: ros,
                name: "chatter", // "/my_topic"
                messageType: "std_msgs/msg/String", // messageType: "std_msgs/String",
                });
        // --------
        // When we receive a message on /my_topic, 
        // add its data as a list item to the "messages" ul
        my_topic.subscribe((message) => {
                const ul = document.getElementById("messages");
                const newMessage = document.createElement("li");
                newMessage.appendChild(document.createTextNode(message.data));
                ul.appendChild(newMessage);
                });
        // --------
        function publishMessage() {
                var message = new ROSLIB.Message({
                  data: 'The button says hi'
                });
                my_topic.publish(message);
                console.log('Published message:', message.data);         
                }
        // =============================
        // =============================
        const cmdVel = new ROSLIB.Topic({
                ros: ros,
                name: '/cmd_vel',
                messageType: 'geometry_msgs/Twist'
                });
        // --------
        // function sendCommand(command) {
        //         const twist = new ROSLIB.Message({
        //             linear: { x: command.linear, y: 0.0, z: 0.0 },
        //             angular: { x: 0.0, y: 0.0, z: command.angular }
        //         });
        //         cmdVel.publish(twist);
        //         }
        function sendCommand(command) {
                const twist = new ROSLIB.Message({
                    linear: { x: command.linear, y: 0.0, z: 0.0 },
                    angular: { x: 0.0, y: 0.0, z: command.angular }
                });
            
                // Publish the command every 100 milliseconds
                const intervalId = setInterval(() => {
                    cmdVel.publish(twist);
                }, 10000);
            
                // Stop publishing after 10 seconds
                setTimeout(() => {
                    clearInterval(intervalId);
                }, 10000);
            }            
        // =============================
        // =============================
