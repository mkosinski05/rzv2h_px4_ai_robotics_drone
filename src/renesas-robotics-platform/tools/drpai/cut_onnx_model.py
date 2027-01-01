#!/usr/bin/env python3
"""
Cut YOLOv8n ONNX model: remove Detect head post-processing.

Following Renesas guide (How_to_convert_yolov8_onnx_models_V2H.md):
- Input: yolov8n.onnx (234 nodes, 1 output [1,84,8400])
- Output: yolov8n_cut.onnx (167 nodes, 6 raw Conv outputs)

6 outputs (3 scales x 2 branches):
  cv3.0: [1, 80, 80, 80] — class features, stride 8
  cv2.0: [1, 64, 80, 80] — bbox features, stride 8
  cv3.1: [1, 80, 40, 40] — class features, stride 16
  cv2.1: [1, 64, 40, 40] — bbox features, stride 16
  cv3.2: [1, 80, 20, 20] — class features, stride 32
  cv2.2: [1, 64, 20, 20] — bbox features, stride 32
"""
import onnx
import sys
import os

INPUT_MODEL = "yolov8n.onnx"
OUTPUT_MODEL = "yolov8n_cut.onnx"

# Input name
input_names = ["images"]

# Output names: raw Conv outputs BEFORE Detect head post-processing
# Order: cv3.0, cv2.0, cv3.1, cv2.1, cv3.2, cv2.2
output_names = [
    "/model.22/cv3.0/cv3.0.2/Conv_output_0",  # class, scale 0 (80x80)
    "/model.22/cv2.0/cv2.0.2/Conv_output_0",  # bbox,  scale 0 (80x80)
    "/model.22/cv3.1/cv3.1.2/Conv_output_0",  # class, scale 1 (40x40)
    "/model.22/cv2.1/cv2.1.2/Conv_output_0",  # bbox,  scale 1 (40x40)
    "/model.22/cv3.2/cv3.2.2/Conv_output_0",  # class, scale 2 (20x20)
    "/model.22/cv2.2/cv2.2.2/Conv_output_0",  # bbox,  scale 2 (20x20)
]

def main():
    if not os.path.exists(INPUT_MODEL):
        print(f"ERROR: {INPUT_MODEL} not found!")
        sys.exit(1)

    print(f"Loading {INPUT_MODEL}...")
    model = onnx.load(INPUT_MODEL)
    print(f"  Nodes: {len(model.graph.node)}")
    print(f"  Inputs: {[i.name for i in model.graph.input]}")
    print(f"  Outputs: {[o.name for o in model.graph.output]}")

    # Verify output tensor names exist in the graph
    all_tensor_names = set()
    for node in model.graph.node:
        for out in node.output:
            all_tensor_names.add(out)

    for name in output_names:
        if name not in all_tensor_names:
            print(f"WARNING: Output tensor '{name}' not found in graph!")
            print("Available tensors containing 'cv2' or 'cv3':")
            for t in sorted(all_tensor_names):
                if 'cv2' in t or 'cv3' in t:
                    print(f"  {t}")
            sys.exit(1)

    print(f"\nExtracting model...")
    print(f"  Inputs:  {input_names}")
    print(f"  Outputs: {len(output_names)} tensors")
    for name in output_names:
        print(f"    - {name}")

    onnx.utils.extract_model(INPUT_MODEL, OUTPUT_MODEL, input_names, output_names)

    # Verify output
    cut_model = onnx.load(OUTPUT_MODEL)
    print(f"\n=== Result ===")
    print(f"  Output file: {OUTPUT_MODEL}")
    print(f"  Nodes: {len(model.graph.node)} -> {len(cut_model.graph.node)}")
    print(f"  Outputs:")
    for o in cut_model.graph.output:
        shape = [d.dim_value for d in o.type.tensor_type.shape.dim]
        print(f"    {o.name}: {shape}")

    size_mb = os.path.getsize(OUTPUT_MODEL) / (1024 * 1024)
    print(f"  Size: {size_mb:.1f} MB")
    print(f"\nDone! Model saved to {OUTPUT_MODEL}")

if __name__ == "__main__":
    main()
