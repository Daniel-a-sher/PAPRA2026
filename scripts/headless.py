import os
import sys
import argparse
import time

import cv2
import numpy as np
from ultralytics import YOLO


def load_model(model_path):
    if (not os.path.exists(model_path)):
        raise FileNotFoundError(f"Model path is invalid: {model_path}")
    model = YOLO(model_path, task='detect')
    return model, model.names

def determine_source_type(img_source):
    img_ext_list = ['.jpg','.JPG','.jpeg','.JPEG','.png','.PNG','.bmp','.BMP']
    vid_ext_list = ['.avi','.mov','.mp4','.mkv','.wmv']

    if os.path.isdir(img_source):
        return 'folder'
    elif os.path.isfile(img_source):
        _, ext = os.path.splitext(img_source)
        if ext in img_ext_list:
            return 'image'
        elif ext in vid_ext_list:
            return 'video'
        else:
            raise ValueError(f'File extension {ext} is not supported.')
    elif 'usb' in img_source:
        return 'usb'
    elif 'picamera' in img_source:
        return 'picamera'
    else:
        raise ValueError(f'Input {img_source} is invalid. Please try again.')

def capture_single_frame(source_type, img_source, user_res=None):
    """Capture a single frame from the specified source."""
    
    if source_type == 'usb':
        # Extract camera index
        cap_arg = int(img_source[3:])
        cap = cv2.VideoCapture(cap_arg)
        
        # Set resolution if specified
        if user_res:
            resW, resH = int(user_res.split('x')[0]), int(user_res.split('x')[1])
            cap.set(3, resW)
            cap.set(4, resH)
        
        # Capture frame
        ret, frame = cap.read()
        cap.release()
        
        if not ret or frame is None:
            raise RuntimeError('Unable to read frame from USB camera')
        
        return frame
    
    elif source_type == 'picamera':
        from picamera2 import Picamera2
        
        cap = Picamera2()
        
        # Configure with user resolution if specified
        if user_res:
            resW, resH = int(user_res.split('x')[0]), int(user_res.split('x')[1])
            config = cap.create_video_configuration(main={"format": 'RGB888', "size": (resW, resH)})
        else:
            config = cap.create_video_configuration(main={"format": 'RGB888'})
        
        cap.configure(config)
        cap.start()
        
        # Give the camera a moment to adjust
        time.sleep(0.5)
        
        # Capture frame
        frame = cap.capture_array()
        cap.stop()
        
        if frame is None:
            raise RuntimeError('Unable to read frame from Picamera')
        
        return frame
    
    else:
        raise ValueError(f"Snapshot capture only supported for 'usb' and 'picamera' sources, got: {source_type}")

def detect_objects_headless(target_object, model_path, img_source, min_thresh=0.5, user_res=None, save_snapshot=False):
    """
    Headless version: capture a single snapshot and analyze it.
    Returns target object name and count.
    """
    
    model, labels = load_model(model_path)
    source_type = determine_source_type(img_source)

    if target_object not in ["red cube", "green cube", "blue cube"]:
        raise ValueError(f"Classname: '{target_object}' is not included.")

    # Handle image and folder sources
    if source_type in ['image', 'folder']:
        if source_type == 'image':
            frames_to_process = [img_source]
        else:  # folder
            import glob
            img_ext_list = ['.jpg','.JPG','.jpeg','.JPEG','.png','.PNG','.bmp','.BMP']
            filelist = glob.glob(img_source + '/*')
            frames_to_process = []
            for file in filelist:
                _, file_ext = os.path.splitext(file)
                if file_ext in img_ext_list:
                    frames_to_process.append(file)
        
        all_results = []
        for img_path in frames_to_process:
            frame = cv2.imread(img_path)
            if frame is None:
                print(f"Warning: Could not read image {img_path}")
                continue
            
            result = process_frame(frame, model, labels, min_thresh, target_object)
            result['source'] = img_path
            all_results.append(result)
            
            if save_snapshot:
                annotated_frame = annotate_frame(frame.copy(), result['detections'], labels)
                output_path = f"snapshot_{os.path.basename(img_path)}"
                cv2.imwrite(output_path, annotated_frame)
                print(f"Saved annotated snapshot to {output_path}")
        
        return all_results
    
    # Handle camera sources with single snapshot
    elif source_type in ['usb', 'picamera']:
        print(f"Capturing single frame from {source_type}...")
        frame = capture_single_frame(source_type, img_source, user_res)
        
        result = process_frame(frame, model, labels, min_thresh, target_object)
        
        if save_snapshot:
            annotated_frame = annotate_frame(frame.copy(), result['detections'], labels)
            timestamp = time.strftime("%Y%m%d_%H%M%S")
            output_path = f"snapshot_{timestamp}.jpg"
            cv2.imwrite(output_path, annotated_frame)
            print(f"Saved annotated snapshot to {output_path}")
        
        return result
    
    else:
        raise ValueError(f"Source type {source_type} not supported")

def process_frame(frame, model, labels, min_thresh, target_object):
    """Process a single frame and return detection results."""
    
    # Run inference
    results = model(frame, verbose=False)
    detections = results[0].boxes
    
    detections_list = []
    target_object_count = 0
    total_object_count = 0
    
    # Process each detection
    for i in range(len(detections)):
        # Get bounding box coordinates
        xyxy_tensor = detections[i].xyxy.cpu()
        xyxy = xyxy_tensor.numpy().squeeze()
        xmin, ymin, xmax, ymax = xyxy.astype(int)
        
        # Get class info
        classidx = int(detections[i].cls.item())
        classname = labels[classidx]
        
        # Get confidence
        conf = detections[i].conf.item()
        
        # Store detection if confidence is high enough
        if conf > min_thresh:
            detection_info = {
                'class': classname,
                'confidence': conf,
                'bbox': [xmin, ymin, xmax, ymax]
            }
            detections_list.append(detection_info)
            
            total_object_count += 1
            if classname == target_object:
                target_object_count += 1
    
    return {
        'total_objects': total_object_count,
        'target_objects': target_object_count,
        'target_name': target_object,
        'detections': detections_list
    }

def annotate_frame(frame, detections, labels):
    """Annotate frame with bounding boxes (for saving snapshots)."""
    
    # Set bounding box colors (using the Tableu 10 color scheme)
    bbox_colors = [(164,120,87), (68,148,228), (93,97,209), (178,182,133), (88,159,106), 
                   (96,202,231), (159,124,168), (169,162,241), (98,118,150), (172,176,184)]
    
    for detection in detections:
        xmin, ymin, xmax, ymax = detection['bbox']
        classname = detection['class']
        conf = detection['confidence']
        
        # Get class index for color
        classidx = labels.index(classname) if classname in labels else 0
        color = bbox_colors[classidx % 10]
        
        # Draw rectangle
        cv2.rectangle(frame, (xmin, ymin), (xmax, ymax), color, 2)
        
        # Draw label
        label = f'{classname}: {int(conf*100)}%'
        labelSize, baseLine = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        label_ymin = max(ymin, labelSize[1] + 10)
        cv2.rectangle(frame, (xmin, label_ymin-labelSize[1]-10), 
                     (xmin+labelSize[0], label_ymin+baseLine-10), color, cv2.FILLED)
        cv2.putText(frame, label, (xmin, label_ymin-7), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    
    return frame

def print_results(results):
    """Print detection results in a readable format."""
    
    if isinstance(results, list):
        # Multiple images
        total_target = sum(r['target_objects'] for r in results)
        print(f"\nProcessed {len(results)} images")
        for i, result in enumerate(results):
            print(f"\nImage {i+1}: {result.get('source', 'Unknown')}")
            print(f"  Total objects detected: {result['total_objects']}")
            print(f"  Target objects ({result['target_name']}): {result['target_objects']}")
            if result['detections']:
                print("  Detections:")
                for det in result['detections']:
                    print(f"    - {det['class']}: {det['confidence']:.2%} at {det['bbox']}")
        print(f"\nTotal target objects across all images: {total_target}")
    else:
        # Single result
        print(f"\nDetection Results:")
        print(f"Total objects detected: {results['total_objects']}")
        print(f"Target objects ({results['target_name']}): {results['target_objects']}")
        if results['detections']:
            print("\nDetections:")
            for det in results['detections']:
                print(f"  - {det['class']}: {det['confidence']:.2%} at {det['bbox']}")

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument('--target', help='The classname of the object you wanted to count, should only include this 3 --> [red, green, blue]',
                        required=True)
    parser.add_argument('--model', help='Path to YOLO model file (example: "runs/detect/train/weights/best.pt")',
                        required=True)
    parser.add_argument('--source', help='Image source, can be image file ("test.jpg"), \
                        image folder ("test_dir"), or camera index ("usb0", "picamera0")', 
                        required=True)
    parser.add_argument('--thresh', help='Minimum confidence threshold for displaying detected objects (example: "0.4")',
                        default=0.5)
    parser.add_argument('--resolution', help='Resolution in WxH for camera capture (example: "640x480")',
                        default=None)
    parser.add_argument('--save', help='Save annotated snapshot to file',
                        action='store_true')

    args = parser.parse_args()
    
    try:
        results = detect_objects_headless(
            target_object=args.target + " cube",
            model_path=args.model,
            img_source=args.source,
            min_thresh=float(args.thresh),
            user_res=args.resolution,
            save_snapshot=args.save
        )
        
        print_results(results)
        
        # Return exit code based on results
        if isinstance(results, list):
            total_target = sum(r['target_objects'] for r in results)
        else:
            total_target = results['target_objects']
            
        sys.exit(0 if total_target > 0 else 1)
        
    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)
