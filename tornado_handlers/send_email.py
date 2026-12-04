""" Methods for sending notification emails """
from __future__ import print_function

import sys
import os

from smtplib import SMTP_SSL as SMTP       # this invokes the secure SMTP protocol
                                           # (port 465, uses SSL)
# from smtplib import SMTP                  # use this for standard SMTP protocol
                                           # (port 25, no encryption)
from email.mime.text import MIMEText

# this is needed for the following imports
sys.path.append(os.path.join(os.path.dirname(os.path.realpath(__file__)), 'plot_app'))
from config import *


def send_notification_email(email_address, plot_url, delete_url, info):
    """ send a notification email after uploading a plot
        :param info: dictionary with additional info
    """

    if email_address == '':
        return True

    description = info['description']
    if description == '':
        description = info['airframe']
        if 'vehicle_name' in info:
            description = f"{description} - {info['vehicle_name']}"

    subject = f"Log File uploaded ({description})"
    if len(subject) > 78: # subject should not be longer than that
        subject = subject[:78]
    destination = [email_address]

    content = f"""\
Hi there!

Your uploaded log file is available under:
{plot_url}

Description: {info['description']}
Feedback: {info['feedback']}
Vehicle type: {info['type']}
Airframe: {info['airframe']}
Hardware: {info['hardware']}
Vehicle UUID: {info['uuid']}
Software git hash: {info['software']}
Upload file name: {info['upload_filename']}

Use the following link to delete the log:
{delete_url}
"""

    return _send_email(destination, subject, content)


def send_flightreport_email(destination, plot_url, rating_description,
                            wind_speed, delete_url, uploader_email, info):
    """ send notification email for a flight report upload """

    if len(destination) == 0:
        return True

    content = f"""\
Hi

A new flight report just got uploaded:
{plot_url}

Description: {info['description']}
Feedback: {info['feedback']}
Rating: {rating_description}
Wind Speed: {wind_speed}
Uploader: {uploader_email}

Vehicle type: {info['type']}
Airframe: {info['airframe']}
Hardware: {info['hardware']}
Vehicle UUID: {info['uuid']}
Software git hash: {info['software']}

Use the following link to delete the log:
{delete_url}
"""

    description = info['description']
    if description == '':
        description = info['airframe']
        if 'vehicle_name' in info:
            description = f"{description} - {info['vehicle_name']}"

    subject = f"Flight Report uploaded ({description})"
    if info['rating'] == 'crash_sw_hw':
        subject = '[CRASH] '+subject
    if len(subject) > 78: # subject should not be longer than that
        subject = subject[:78]

    return _send_email(destination, subject, content)


def _send_email(destination, subject, content):
    """ common method for sending an email to one or more destinations """

    # typical values for text_subtype are plain, html, xml
    text_subtype = 'plain'

    try:
        msg = MIMEText(content, text_subtype)
        msg['Subject'] = subject
        sender = email_config['sender']
        msg['From'] = sender # some SMTP servers will do this automatically

        conn = SMTP(email_config['smtpserver'], timeout=15)
        conn.set_debuglevel(False)
        conn.login(email_config['user_name'], email_config['password'])
        try:
            conn.sendmail(sender, destination, msg.as_string())
        finally:
            conn.quit()

    except Exception as exc:
        print(f"mail failed; {exc!s}")
        return False
    return True
