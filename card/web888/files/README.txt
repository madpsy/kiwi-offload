kiwi-offload for the Web-888

1. Put the card in the Web-888, connect the network and switch it on. The first start takes a few minutes.
2. Web page: http://web-888.local:8073/
   No router (a cable straight to a PC): http://169.254.88.88:8073/ and use that address in step 3 too.
3. Log in: ssh debian@web-888.local   password: web888   Change it with: passwd
   Everyone who reads this knows that password. Don't let the board be reached from the internet before you change it.

To log in with an SSH key, put your public key in a file called authorized_keys in this folder (one key per line).
Admin page: http://web-888.local:8073/admin.html
Its password is random: log in as in step 3 and it is shown
Is all well? Log in and type: kiwi-offload        (kiwi-offload help shows what else it does, such as changing the mode)
Settings: ~/ko/kiwi-offload.conf   After a change: sudo ~/ko/kiwi-offload.sh restart
Logging in shows all of this too.
