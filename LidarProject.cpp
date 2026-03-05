// ProLabProject1.cpp : This file contains the 'main' function. Program execution begins and ends there.
//

#define NOGDI       // Exclude GDI functions to avoid conflicts with raylib
#define NOUSER      // Exclude USER functions (ShowCursor, LoadImage, etc.) to avoid conflicts with raylib
#define MMNOSOUND   // Exclude SOUND functions (PlaySoundW, etc.) to avoid conflicts with raylib
#pragma warning(disable: 4996)
#include <curl/curl.h> // Library for downloading files via URL
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h> // For mathematical operations
#ifndef M_PI // If M_PI is not defined
#define M_PI 3.14159265358979323846 // Define 'M_PI' constant
#endif
#include "raylib.h" // For graphical visualization
#include <time.h> // For srand and rand functions


typedef struct Dots // Structure for non-NaN points
{
    double x;
    double y;
} Dots;

typedef struct Line // Line equation: Ax + By + C = 0
{
    double A;
    double B;
    double C;
    int SupportCount;
    Dots startPoint; // Start point of the segment
    Dots endPoint;   // End point of the segment
} Line;

static double MedianDouble(double* a, int n)
{
    if (n <= 0) return 0.0;
    double* tmp = (double*)malloc(n * sizeof(double));
    if (!tmp) return 0.0;
    for (int i = 0; i < n; ++i) tmp[i] = a[i];
    // Simple selection sort (efficient for small n)
    for (int i = 0; i < n - 1; ++i)
    {
        int minIdx = i;
        for (int j = i + 1; j < n; ++j) if (tmp[j] < tmp[minIdx]) minIdx = j;
        if (minIdx != i) { double t = tmp[i]; tmp[i] = tmp[minIdx]; tmp[minIdx] = t; }
    }
    double med = (n % 2) ? tmp[n / 2] : 0.5 * (tmp[n / 2 - 1] + tmp[n / 2]);
    free(tmp);
    return med;
}

static int IsPointOnSegment(const Line* seg, Dots p, double pad)
{
    double sx = seg->startPoint.x, sy = seg->startPoint.y;
    double ex = seg->endPoint.x, ey = seg->endPoint.y;
    double dx = ex - sx, dy = ey - sy;
    double len = sqrt(dx * dx + dy * dy);
    if (len < 1e-9) return 0; // Invalid segment length
    dx /= len; dy /= len; // Direction unit vector
    double vx = p.x - sx, vy = p.y - sy;
    double t = vx * dx + vy * dy; // Distance along segment [0, len]
    if (t < -pad || t > len + pad) return 0;
    // Perpendicular distance check
    Line l = *seg;
    double dist = fabs(l.A * p.x + l.B * p.y + l.C) / sqrt(l.A * l.A + l.B * l.B);
    return dist <= (pad + 1e-6);
}


typedef struct ProjectedPoint // Represents a point projected onto a line
{
    double t;
    Dots p;
} ProjectedPoint;

static int CompareProjectedPoint(const void* a, const void* b)
{
    double dt = ((const ProjectedPoint*)a)->t - ((const ProjectedPoint*)b)->t;
    return (dt < 0.0) ? -1 : (dt > 0.0 ? 1 : 0);
}

Line createLineFromPoints(Dots p1, Dots p2) // Create a line equation from two points
{
    Line l;
    l.A = p2.y - p1.y;
    l.B = p1.x - p2.x;
    l.C = -l.A * p1.x - l.B * p1.y;
    l.SupportCount = 0;
    l.startPoint = p1;
    l.endPoint = p2;
    return l;
}

double getDistancePointToLine(Dots p, Line l) // Calculate perpendicular distance from point to line
{
    return fabs(l.A * p.x + l.B * p.y + l.C) / sqrt(l.A * l.A + l.B * l.B);
}

int getLineIntersection(Line l1, Line l2, double* intersection_x_ptr, double* intersection_y_ptr) // Calculate intersection of two lines
{
    double D = l1.A * l2.B - l2.A * l1.B; // Determinant (D) = A1*B2 - A2*B1
    if (fabs(D) < 0.000001)
    {
        return 0; // Parallel lines, no intersection
    } // Lines intersect at infinity or not at all. Return 0.
    // Using Cramer's rule to find Dx and Dy
    double Dx = (l2.C * l1.B) - (l1.C * l2.B); // Dx = C2*B1 - C1*B2
    double Dy = (l2.A * l1.C) - (l1.A * l2.C); // Dy = A2*C1 - A1*C2
    *intersection_x_ptr = Dx / D;
    *intersection_y_ptr = Dy / D;
    return 1; // Intersection found and values calculated
}

double getAngleBetweenLines(Line l1, Line l2) // Calculate angle between two lines in degrees
{
    // Calculate angle using dot product formula
    double dot_product = l1.A * l2.A + l1.B * l2.B;
    double mag1 = sqrt(l1.A * l1.A + l1.B * l1.B);
    double mag2 = sqrt(l2.A * l2.A + l2.B * l2.B);

    if (mag1 * mag2 < 0.000001) // Check for division by zero (if lines are invalid)
    {
        return 0.0; // Assume no angle (or 0)
    }
    double aci_radyan = acos(fabs(dot_product) / (mag1 * mag2)); // Use absolute value to always find the acute angle (0-90)
    double aci_derece = aci_radyan * (180.0 / M_PI); // Convert radians to degrees
    return aci_derece;
}

double getDistanceBetweenPoints(Dots p1, Dots p2) // Calculate Euclidean distance between two points
{
    double dx = p1.x - p2.x;
    double dy = p1.y - p2.y;
    return sqrt(dx * dx + dy * dy);
}

typedef struct Intersection
{
    double x; // Intersection point X coordinate
    double y; // Intersection point Y coordinate
    double IntersectionAngle; // Angle between lines in degrees
    double DistanceToRobot; // Distance to the robot origin (0,0) in meters
} Intersection;

// Performs the task of original Vector2Scale: v * scale
Vector2 Vector2ScaleDMN(Vector2 v, float scale) // Vector scaling function created to prevent library conflict due to .cpp extension
{
    Vector2 result;
    result.x = v.x * scale;
    result.y = v.y * scale;
    return result;
}

// Performs the task of original Vector2Add: v1 + v2
Vector2 Vector2AddDMN(Vector2 v1, Vector2 v2) // Vector addition function created to prevent library conflict due to .cpp extension
{
    Vector2 result;
    result.x = v1.x + v2.x;
    result.y = v1.y + v2.y;
    return result;
}

static size_t write_data_to_file(void* ptr, size_t size, size_t nmemb, void* stream)
{
    size_t written = fwrite(ptr, size, nmemb, (FILE*)stream);
    return written;
}

int download_toml_file(const char* url, const char* output_filename) // Function to download TOML file using libcurl
{
    CURL* curl_handle = curl_easy_init(); // Start a new CURL session
    if (!curl_handle)
    {
        return 1; // Error
    }
    FILE* output_file = fopen(output_filename, "wb"); // Open output file in binary write mode
    if (!output_file)
    {
        fprintf(stderr, "Error: Could not open output file (%s).\n", output_filename);
        curl_easy_cleanup(curl_handle);
        return 1;
    }
    printf("Downloading file: %s\n", url);
    curl_easy_setopt(curl_handle, CURLOPT_URL, url);
    curl_easy_setopt(curl_handle, CURLOPT_WRITEFUNCTION, write_data_to_file);
    curl_easy_setopt(curl_handle, CURLOPT_WRITEDATA, output_file);
    curl_easy_setopt(curl_handle, CURLOPT_FOLLOWLOCATION, 1L);
    CURLcode res = curl_easy_perform(curl_handle); // Perform the request
    fclose(output_file); // Close the file
    if (res != CURLE_OK)  // Error check
    {
        printf("Download failed: %s\n", curl_easy_strerror(res));
        curl_easy_cleanup(curl_handle);
        return 1; // Error
    }
    printf("Download successful.\n");
    curl_easy_cleanup(curl_handle); // Cleanup session
    return 0; // Success
}


Line refineLineWithPCA(Dots* inliers, int inlierCount)  // Refine the line using PCA (Principal Component Analysis)
{
    Line refinedLine;

    if (inlierCount < 2)
    {
        refinedLine.A = 0; refinedLine.B = 0; refinedLine.C = 0;
        refinedLine.SupportCount = 0;
        refinedLine.startPoint = { 0.0, 0.0 };
        refinedLine.endPoint = { 0.0, 0.0 };
        return refinedLine;
    }

    // Centroid (Mean)
    double mean_x = 0.0;
    double mean_y = 0.0;
    for (int i = 0; i < inlierCount; i++)
    {
        mean_x += inliers[i].x;
        mean_y += inliers[i].y;
    }
    mean_x /= inlierCount;
    mean_y /= inlierCount;


    double Sxx = 0.0, Sxy = 0.0, Syy = 0.0; // Covariance components
    for (int i = 0; i < inlierCount; i++)
    {
        double dx = inliers[i].x - mean_x;
        double dy = inliers[i].y - mean_y;
        Sxx += dx * dx;
        Sxy += dx * dy;
        Syy += dy * dy;
    }

    //  PCA/TLS: phi = 0.5 * atan2(2*Sxy, Sxx - Syy)
    double phi = 0.5 * atan2(2.0 * Sxy, Sxx - Syy);

    // Direction and normal (unit) vectors
    double dir_x = cos(phi);
    double dir_y = sin(phi);
    double n_x = -sin(phi);
    double n_y = cos(phi);

    refinedLine.A = n_x;
    refinedLine.B = n_y;
    refinedLine.C = -(refinedLine.A * mean_x + refinedLine.B * mean_y);
    refinedLine.SupportCount = inlierCount;

    // Segment endpoints: projection range
    // Limit segment by supporting points, do not extend too far
    double tMin = 1e9, tMax = -1e9;
    for (int i = 0; i < inlierCount; i++)
    {
        double px = inliers[i].x - mean_x;
        double py = inliers[i].y - mean_y;
        double t = px * dir_x + py * dir_y;
        if (t < tMin) tMin = t;
        if (t > tMax) tMax = t;
    }

    // Keep segment within the range of supporting points and add only a 10cm margin
    double margin = 0.10; // 10cm margin
    double segmentStart = tMin - margin;
    double segmentEnd = tMax + margin;

    refinedLine.startPoint.x = mean_x + segmentStart * dir_x;
    refinedLine.startPoint.y = mean_y + segmentStart * dir_y;
    refinedLine.endPoint.x = mean_x + segmentEnd * dir_x;
    refinedLine.endPoint.y = mean_y + segmentEnd * dir_y;

    return refinedLine;
}



int main()
{
    curl_global_init(CURL_GLOBAL_ALL);
    int secim = -1; // Initialize with an invalid value to enter the loop
    FILE* Toml = NULL;
    const char* toml_dosya_yolu = "C:\\Users\\dmnka\\source\\repos\\ProLabProject1\\x64\\Debug\\scan_data_NaN.toml";
    const char* url_to_download = NULL;
    int islem_basarili = 0; // 0 = Error/Failed, 1 = Success
    do
    {
        printf("\n--- LIDAR Data Source Selection ---\n");
        printf("  [0] Local File (scan_data_NaN.toml)\n");
        printf("  [1] Server 1 (lidar1.toml)\n");
        printf("  [2] Server 2 (lidar2.toml)\n");
        printf("  [3] Server 3 (lidar3.toml)\n");
        printf("  [4] Server 4 (lidar4.toml)\n");
        printf("  [5] Server 5 (lidar5.toml)\n");
        printf("Please make a selection (0-5): ");
        if (scanf("%d", &secim) != 1) // If input is not an integer
        {
            secim = -1; // Invalidate
            while (getchar() != '\n'); // Clear input buffer
        }
        if (secim < 0 || secim > 5) // Check input range
        {
            printf("Invalid selection! Please enter a value between 0 and 5.\n");
        }

    } while (secim < 0 || secim > 5);
    switch (secim)
    {
    case 0:
        printf("Local file selected.\n");
        url_to_download = NULL;
        islem_basarili = 1; // Local file accepted as successful
        break;
    case 1: url_to_download = "http://abilgisayar.kocaeli.edu.tr/lidar1.toml"; break;
    case 2: url_to_download = "http://abilgisayar.kocaeli.edu.tr/lidar2.toml"; break;
    case 3: url_to_download = "http://abilgisayar.kocaeli.edu.tr/lidar3.toml"; break;
    case 4: url_to_download = "http://abilgisayar.kocaeli.edu.tr/lidar4.toml"; break;
    case 5: url_to_download = "https://raw.githubusercontent.com/reykar0715/scandataNaN/refs/heads/main/scan_data_NaN5.toml"; break;
    }
    if (url_to_download != NULL)  // Downloading process (if selection is 1-5)
    {
        if (download_toml_file(url_to_download, toml_dosya_yolu) == 0)
        {
            islem_basarili = 1;
        }
        else // If download fails
        {
            islem_basarili = 0;
        }
    }
    if (islem_basarili) // If download is successful or local file selected
    {
        Toml = fopen(toml_dosya_yolu, "rb");
        if (Toml == NULL) // If file could not be opened
        {
            printf("CRITICAL ERROR: Could not open file! %s\n", toml_dosya_yolu);
            return 1; // Stop program
        }
        printf("TOML file successfully opened in 'rb' mode.\n");
    }
    else // If download fails
    {
        printf("File could not be opened in read mode due to download error.\n");
        return 1; // Stop program
    }
    fseek(Toml, 0, SEEK_END); // Move file pointer to end
    long DosyaUzunlugu = ftell(Toml); // Get position of pointer (file size)
    rewind(Toml); // Reset pointer to beginning
    char* TomlString = (char*)malloc(DosyaUzunlugu + 1); // Allocate memory for file content // +1 byte for null character
    if (TomlString == NULL)
    {
        printf("Memory allocation failed!\n"); // Print error if memory allocation fails
        fclose(Toml); // Close file
        return 1;
    }
    size_t Kontrol = fread(TomlString, 1, DosyaUzunlugu, Toml); // Read file content
    if (Kontrol != DosyaUzunlugu)
    {
        printf("File could not be read!\n"); // Print error if read fails
        free(TomlString); // Free memory
        fclose(Toml); // Close file
        return 1;
    }
    TomlString[DosyaUzunlugu] = '\0'; // Add null character
    printf("%s\n", TomlString); // Print file content
    fclose(Toml); // Close TOML file
    curl_global_cleanup();
    double AngleInc, AngleMin, AngleMax, RangeMin, RangeMax;
    char* Adress1 = strstr(TomlString, "angle_increment = "); // Assign angle_increment line to Adress1 pointer
    if (Adress1 == NULL) // If angle_increment line not found
    {
        printf("angle_increment not found!\n"); // Print error message
        free(TomlString); // Free memory
        return 1;
    }
    sscanf(Adress1, "angle_increment = %lf", &AngleInc); // Read angle_increment value
    char* Adress2 = strstr(TomlString, "angle_min = "); // Assign angle_min line to Adress2 pointer
    if (Adress2 == NULL) // If angle_min line not found
    {
        printf("angle_min not found!\n"); // Print error message
        free(TomlString); // Free memory
        return 1;
    }
    sscanf(Adress2, "angle_min = %lf", &AngleMin); // Read angle_min value
    char* Adress3 = strstr(TomlString, "angle_max = "); // Assign angle_max line to Adress3 pointer
    if (Adress3 == NULL) // If angle_max line not found
    {
        printf("angle_max not found!\n"); // Print error message
        free(TomlString); // Free memory
        return 1;
    }
    sscanf(Adress3, "angle_max = %lf", &AngleMax); // Read angle_max value
    char* Adress4 = strstr(TomlString, "range_min = "); // Assign range_min line to Adress4 pointer
    if (Adress4 == NULL) // If range_min line not found
    {
        printf("range_min not found!\n"); // Print error message
        free(TomlString); // Free memory
        return 1;
    }
    sscanf(Adress4, "range_min = %lf", &RangeMin); // Read range_min value
    char* Adress5 = strstr(TomlString, "range_max = "); // Assign range_max line to Adress5 pointer
    if (Adress5 == NULL) // If range_max line not found
    {
        printf("range_max not found!\n"); // Print error message
        free(TomlString); // Free memory
        return 1;
    }
    sscanf(Adress5, "range_max = %lf", &RangeMax); // Read range_max value
    printf("Range Min: %lf\n", RangeMin); // Print range_min value
    printf("Range Max: %lf\n", RangeMax); // Print range_max value
    printf("Angle Increment: %lf\n", AngleInc); // Print angle_increment value
    printf("Angle Min: %lf\n", AngleMin); // Print angle_min value
    printf("Angle Max: %lf\n", AngleMax); // Print angle_max value
    int NumberOfRanges = (int)round((AngleMax - AngleMin) / AngleInc) + 1; // Calculate number of elements in ranges array
    printf("Number of Ranges: %d\n", NumberOfRanges); // Print number of elements
    char* RangesStartingAdress = strstr(TomlString, "ranges = ["); // Assign ranges line to pointer
    if (RangesStartingAdress == NULL) // If ranges line not found
    {
        // Try without spaces: "ranges=["
        RangesStartingAdress = strstr(TomlString, "ranges=[");
    }
    if (RangesStartingAdress == NULL) // Still not found
    {
        printf("Ranges not found! (Expected \"ranges = [\" or \"ranges=[\")\n");
        free(TomlString);
        return 1;
    }
    char* DataStarting = strchr(RangesStartingAdress, '[');
    if (!DataStarting) { printf("ERROR: '[' not found for 'ranges'!\n"); free(TomlString); return 1; }
    DataStarting += 1; // Start after '['
    char* DataEnd = strchr(DataStarting, ']');
    if (DataEnd == NULL) {
        printf("ERROR: Closing bracket ']' not found in 'ranges' array!\n");
        free(TomlString);
        return 1;
    }
    // Temporarily terminate
    char saved = *DataEnd;
    *DataEnd = '\0';

    // Parse comma-separated array robustly: handles spaces and skips empty elements
    int cap = NumberOfRanges;
    double* Ranges = (double*)malloc(cap * sizeof(double));
    if (!Ranges) { printf("Memory allocation failed!\n"); free(TomlString); return 1; }
    int DatasRead = 0;
    const char* p = DataStarting;
    while (*p && DatasRead < NumberOfRanges)  // FIX: Read only as much as needed
    {
        while (*p && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == ',')) p++;
        if (!*p) break;
        char* endptr = NULL;
        double val = strtod(p, &endptr);
        if (endptr == p) { // if not a number, advance
            p++;
            continue;
        }
        Ranges[DatasRead++] = val;
        p = endptr;
    }
    *DataEnd = saved;

    printf("Reading complete. %d data points read from file.\n", DatasRead);
    printf("Expected range count: %d\n", NumberOfRanges);
    if (DatasRead != NumberOfRanges)
    {
        printf("WARNING: Calculated range count (%d) mismatch with file data (%d)!\n", NumberOfRanges, DatasRead);
        NumberOfRanges = DatasRead;
        printf("Program will continue with %d range data points found.\n", NumberOfRanges);
    }
    printf("Ranges Array:\n");
    for (int i = 0; i < NumberOfRanges; i++)
    {
        printf("%lf\n", Ranges[i]); // Print ranges array
    }
    double* x = (double*)malloc(NumberOfRanges * sizeof(double));
    if (x == NULL)
    {
        printf("Memory allocation failed!\n"); // Print error if allocation fails
        free(TomlString); // Free memory
        free(Ranges); // Free Ranges array memory
        return 1;
    }
    double* y = (double*)malloc(NumberOfRanges * sizeof(double));
    if (y == NULL)
    {
        printf("Memory allocation failed!\n"); // Print error if allocation fails
        free(TomlString); // Free memory
        free(Ranges); // Free Ranges array memory
        free(x); // Free X array memory
        return 1;
    }
    double* Angles = (double*)malloc(NumberOfRanges * sizeof(double));
    if (Angles == NULL)
    {
        printf("Memory allocation failed!\n"); // Print error if allocation fails
        free(TomlString); // Free memory
        free(Ranges); // Free Ranges array memory
        free(x); // Free X array memory
        free(y); // Free Y array memory
        return 1;
    }
    for (int i = 0; i < NumberOfRanges; i++)
    {
        Angles[i] = AngleMin + i * AngleInc; // Calculate each angle value
    }
    int DotCount = 0;
    for (int i = 0; i < NumberOfRanges; i++)
    {
        if (Ranges[i] >= RangeMin && Ranges[i] <= RangeMax && Ranges[i] != -1) // If range value is valid
        {
            x[i] = Ranges[i] * cos(Angles[i]); // Calculate X coordinate
            y[i] = Ranges[i] * sin(Angles[i]); // Calculate Y coordinate
            DotCount++; // Increase valid point count
        }
        else // If range value is invalid
        {
            x[i] = NAN; // Set X to NaN
            y[i] = NAN; // Set Y to NaN
        }
    }
    printf("X and Y Coordinates:\n");
    for (int i = 0; i < NumberOfRanges; i++)
    {
        printf("X[%d]: %lf, Y[%d]: %lf\n", i, x[i], i, y[i]); // Print X and Y coordinates
    }
    printf("Valid Point Count: %d\n", DotCount); // Print valid point count
    free(TomlString); // Free memory
    Dots* DotsArray = (Dots*)malloc(DotCount * sizeof(Dots)); // Create array for valid points
    if (DotsArray == NULL)
    {
        printf("Memory allocation failed!\n");
        free(Ranges);
        free(Angles);
        return 1;
    }
    // Copy valid points and angles to dense array
    Dots* DenseDots = (Dots*)malloc(NumberOfRanges * sizeof(Dots));
    double* DenseAngles = (double*)malloc(NumberOfRanges * sizeof(double));
    if (!DenseDots || !DenseAngles)
    {
        printf("Memory allocation failed!\n");
        free(Ranges); free(Angles); free(x); free(y); free(TomlString);
        return 1;
    }
    int DenseCount = 0;
    for (int i = 0; i < NumberOfRanges; ++i)
    {
        if (!isnan(x[i]) && !isnan(y[i]))
        {
            DenseDots[DenseCount].x = x[i];
            DenseDots[DenseCount].y = y[i];
            DenseAngles[DenseCount] = Angles[i];
            DenseCount++;
        }
    }
    // Assign DenseDots to as the main used arrays
    free(DotsArray); DotsArray = DenseDots; DenseDots = NULL;
    double* Angles2 = DenseAngles; // can be used later
    int DotsIndex = DenseCount;

    printf("Line Detection Starting");
    const double DISTANCE_THRESHOLD = 0.05; // 5 cm
    const double GAP_SPLIT_THRESHOLD = 0.20; // If gap in the same direction > 20cm, count as different segment
    const double SEGMENT_PAD = 0.03; // +/- 3cm padding for segment ends
    const int MinSupporterCount = 8; // Minimum supporters
    const int RANSAC_ITERATIONS = 10000; // Iteration count
    int linesCapacity = 10;
    Line LinesHasFound[20]; // Array for found lines
    int LinesFoundIndex = 0; // Found line counter
    srand(time(NULL)); // For rand() function
    double angleThreshold; // Angle threshold to be highlighted
    printf("\n>>> Intersections above which angle (degrees) should be highlighted?: ");
    scanf("%lf", &angleThreshold);
    printf("Intersections above %lf degrees will be highlighted.\n", angleThreshold);
    Line BestLine; // Best candidate line
    int BestSup = 0; // Best supporter count
    Intersection validIntersections[100]; // Array for valid intersections
    int validIntersectionCount = 0; // Valid intersection counter
    Dots* StandingDots = (Dots*)malloc(DotsIndex * sizeof(Dots));
    if (StandingDots == NULL)
    {
        printf("ERROR: Memory allocation failed for 'StandingDots'!\n");
        return 1;
    }
    memcpy(StandingDots, DotsArray, DotsIndex * sizeof(Dots)); // Copy points
    int StandingDotsCount = DotsIndex;

    while (LinesFoundIndex < 10 && StandingDotsCount >= MinSupporterCount)
    {
        BestSup = 0; // Reset best supporter counter at the start of round
        printf("\n--- RANSAC Round (Remaining Points: %d) ---\n", StandingDotsCount);
        for (int i = 0; i < RANSAC_ITERATIONS; i++) // 10000 RANSAC trials 
        {
            int idx1 = rand() % StandingDotsCount; // Select random indices from 'StandingDots'
            int idx2 = rand() % StandingDotsCount;
            if (idx1 == idx2)
            {
                continue; // Skip if same point is selected
            }
            Dots p1 = StandingDots[idx1]; // Get points based on selected indices
            Dots p2 = StandingDots[idx2];
            Line candidateLine = createLineFromPoints(p1, p2); // Create a candidate line using points
            int currentSupportCount = 0; // Supporter counter for this candidate
            for (int k_idx = 0; k_idx < StandingDotsCount; k_idx++) // Traverse all points in 'StandingDots'
            {
                double distance = getDistancePointToLine(StandingDots[k_idx], candidateLine); // Calculate distance to line for each point
                if (distance < DISTANCE_THRESHOLD) // If closer than threshold (5cm)
                {
                    currentSupportCount++; // Increase supporter count for candidate
                }
            }
            if (currentSupportCount > BestSup) // If this candidate breaks the record
            {
                BestSup = currentSupportCount; // Set new record
                BestLine = candidateLine; // Set as best line
            }
        } // 10000 trials (inner LOOP) finished.
        if (BestSup >= MinSupporterCount) // YES. Line with sufficient supporters found.
        {
            printf("A line found with %d supporters. Applying PCA + Segmentation...\n", BestSup);

            // Collect all inliers
            Dots* inlierPoints = (Dots*)malloc(BestSup * sizeof(Dots));
            if (inlierPoints == NULL)
            {
                printf("ERROR: Memory allocation failed for 'inlierPoints'!\n");
                break;
            }
            int inlierIdx = 0;
            for (int i = 0; i < StandingDotsCount; i++)
            {
                if (getDistancePointToLine(StandingDots[i], BestLine) < DISTANCE_THRESHOLD)
                {
                    if (inlierIdx < BestSup)
                    {
                        inlierPoints[inlierIdx++] = StandingDots[i];
                    }
                }
            }

            // Projection-based clustering to split large gaps on the same line
            double dir_x = BestLine.B, dir_y = -BestLine.A; // line direction is perpendicular to normal (A,B)
            double dn = sqrt(dir_x * dir_x + dir_y * dir_y);
            if (dn > 0.0) { dir_x /= dn; dir_y /= dn; }

            ProjectedPoint* proj = (ProjectedPoint*)malloc(inlierIdx * sizeof(ProjectedPoint));
            if (!proj) { free(inlierPoints); printf("ERROR: No memory for proj\n"); break; }
            for (int i = 0; i < inlierIdx; ++i)
            {
                proj[i].p = inlierPoints[i];
                proj[i].t = proj[i].p.x * dir_x + proj[i].p.y * dir_y; // relative center doesn't matter
            }
            qsort(proj, inlierIdx, sizeof(ProjectedPoint), CompareProjectedPoint);

            // Adaptive gap threshold: median of projection interval differences
            if (inlierIdx >= 3)
            {
                double* gaps = (double*)malloc((inlierIdx - 1) * sizeof(double));
                int gn = 0;
                for (int i = 1; i < inlierIdx; ++i) gaps[gn++] = proj[i].t - proj[i - 1].t;
                double medGap = MedianDouble(gaps, gn);
                free(gaps);
                if (medGap > 0.0)
                {
                    // Adaptive choice between min of GAP_SPLIT_THRESHOLD and 4x median
                    double adaptive = medGap * 4.0;
                    if (adaptive < 0.10) adaptive = 0.10; // Not below 10cm
                    if (adaptive > 0.35) adaptive = 0.35; // Not excessively large
                    // Override with local variable: threshold = min(global, adaptive)
                    double splitTh = (GAP_SPLIT_THRESHOLD < adaptive) ? GAP_SPLIT_THRESHOLD : adaptive;
                    // Find segments (with splitTh)
                    int bestStart = 0, bestLen = 1;
                    int curStart = 0, curLen = 1;
                    for (int i = 1; i < inlierIdx; ++i)
                    {
                        double gap = proj[i].t - proj[i - 1].t;
                        if (gap > splitTh)
                        {
                            if (curLen > bestLen) { bestLen = curLen; bestStart = curStart; }
                            curStart = i; curLen = 1;
                        }
                        else { curLen++; }
                    }
                    if (curLen > bestLen) { bestLen = curLen; bestStart = curStart; }

                    Dots* cluster = (Dots*)malloc(bestLen * sizeof(Dots));
                    if (!cluster) { free(inlierPoints); free(proj); printf("ERROR: No memory for cluster\n"); break; }
                    for (int i = 0; i < bestLen; ++i) cluster[i] = proj[bestStart + i].p;
                    free(inlierPoints);
                    free(proj);

                    Line refinedLine = refineLineWithPCA(cluster, bestLen);
                    free(cluster);

                    refinedLine.SupportCount = bestLen;
                    LinesHasFound[LinesFoundIndex++] = refinedLine;
                }
                else
                {
                    // If median is 0, all inliers are very close: accept as single cluster
                    Dots* cluster = inlierPoints;
                    Line refinedLine = refineLineWithPCA(cluster, inlierIdx);
                    free(proj);
                    free(inlierPoints);
                    refinedLine.SupportCount = inlierIdx;
                    LinesHasFound[LinesFoundIndex++] = refinedLine;
                }
            }
            else
            {
                // If not enough points, take as is
                Line refinedLine = refineLineWithPCA(inlierPoints, inlierIdx);
                free(proj);
                free(inlierPoints);
                refinedLine.SupportCount = inlierIdx;
                LinesHasFound[LinesFoundIndex++] = refinedLine;
            }

            // Remove points only if they are in this segment (close to line and within range)
            Dots* NewStandingDots = (Dots*)malloc(StandingDotsCount * sizeof(Dots));
            if (!NewStandingDots) { printf("ERROR: Memory allocation failed for 'NewStandingDots'!\n"); break; }
            int NewStandingDotsCount = 0;

            Line last = LinesHasFound[LinesFoundIndex - 1];
            for (int i = 0; i < StandingDotsCount; i++)
            {
                if (!IsPointOnSegment(&last, StandingDots[i], SEGMENT_PAD))
                {
                    NewStandingDots[NewStandingDotsCount++] = StandingDots[i];
                }
            }

            free(StandingDots);
            StandingDots = NewStandingDots;
            StandingDotsCount = NewStandingDotsCount;
        }
        else // NO. No line found with sufficient supporters.
        {
            printf("No more lines with sufficient supporters. Terminating RANSAC.\n");
            break; // break while loop
        }

    } // Main 'while' loop finished.

    printf("--- RANSAC Complete. Total %d lines (walls) found. ---\n", LinesFoundIndex);
    free(StandingDots);

    printf("\n--- Intersection Analysis Started (Total %d lines) ---\n", LinesFoundIndex);

    for (int i = 0; i < LinesFoundIndex; i++) // Select 1st line
    {
        for (int j = i + 1; j < LinesFoundIndex; j++) // Select 2nd line
        {
            Line line1 = LinesHasFound[i]; // Get two lines
            Line line2 = LinesHasFound[j];

            // 2 variables to store intersection result
            double intersect_x;
            double intersect_y;

            if (getLineIntersection(line1, line2, &intersect_x, &intersect_y) == 1)
            {
                Dots intersectionPoint; // Variable to hold intersection point
                intersectionPoint.x = intersect_x;
                intersectionPoint.y = intersect_y;

                int onSeg1 = IsPointOnSegment(&line1, intersectionPoint, 0.05); // On segment? (5cm tolerance)
                int onSeg2 = IsPointOnSegment(&line2, intersectionPoint, 0.05);

                if (!(onSeg1 && onSeg2)) // If not on both segments
                {
                    continue;
                } // Skip if outside segment

                // Is intersection close enough to LIDAR points?
                int isNearRealPoint = 0;
                for (int k = 0; k < DotsIndex; k++) // Loop through all real points
                {
                    double dist = getDistanceBetweenPoints(intersectionPoint, DotsArray[k]); // Distance between intersection and real point
                    if (dist < DISTANCE_THRESHOLD) // If closer than 5cm
                    {
                        isNearRealPoint = 1;
                        break; // Break loop
                    }
                }

                if (isNearRealPoint == 0) { continue; } // Skip if not near real data

                double distance_from_robot = sqrt(intersect_x * intersect_x + intersect_y * intersect_y);
                double angle = getAngleBetweenLines(line1, line2);
                printf("[INTERSECTION FOUND] between line %d and %d | (%f, %f) | ANGLE: %.2f | DISTANCE: %.2f\n",
                    i, j, intersect_x, intersect_y, angle, distance_from_robot);

                if (validIntersectionCount < 100)
                {
                    validIntersections[validIntersectionCount].x = intersect_x;
                    validIntersections[validIntersectionCount].y = intersect_y;
                    validIntersections[validIntersectionCount].IntersectionAngle = angle;
                    validIntersections[validIntersectionCount].DistanceToRobot = distance_from_robot;
                    validIntersectionCount++;
                }
            }
        } // 'j' loop finished
    } // 'i' loop finished



    printf("\n--- Graphical Window Initializing ---\n");

    const int screenWidth = 1000;
    const int screenHeight = 800;

    InitWindow(screenWidth, screenHeight, "LIDAR Visualizer"); // Start window
    if (!IsWindowReady()) // If initialization fails...
    {
        printf("ERROR: Raylib window could not be initialized! Check settings.\n");
        return 1;
    }

    Vector2 origin = Vector2{ screenWidth / 2.0f, screenHeight / 2.0f }; // Origin at screen center = (0,0)

    Camera2D camera = { 0 };
    camera.target = Vector2{ 0.0f, 0.0f };
    camera.offset = origin;
    camera.rotation = 0.0f;
    camera.zoom = 150.0f; // Initial zoom (1m = 150px)

    SetTargetFPS(60); // Target 60 FPS

    // --- MAIN DRAWING LOOP ---
    while (!WindowShouldClose()) // Until window closed (ESC or X)
    {
        // --- (Camera Control) ---
        float wheel = GetMouseWheelMove(); // Mouse wheel movement (-1, 0, or 1)
        if (wheel != 0) // If wheel moved
        {
            camera.zoom += (wheel * camera.zoom * 0.05f); // Adjust zoom
            if (camera.zoom < 10.0f) camera.zoom = 10.0f;     // Min zoom limit
            if (camera.zoom > 1000.0f) camera.zoom = 1000.0f; // Max zoom limit
        }
        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) // If right mouse button down
        {
            Vector2 delta = GetMouseDelta(); // Get mouse delta (pixel)
            delta = Vector2ScaleDMN(delta, -1.0f / camera.zoom); // Convert movement to world coordinates
            camera.target = Vector2AddDMN(camera.target, delta); // Pan camera target
        }


        // --- DRAWING ---
        BeginDrawing();                        // Start drawing
        ClearBackground(BLACK);                // Set background to black

        BeginMode2D(camera);                   // Enter 2D camera mode

        Color gridColor = WHITE;
        float gridSpacing = 1.0f; // 1 meter spacing
        int gridSize = 15; // Draw up to +/- 15 meters
        // Calculate thicknesses per frame based on zoom
        float axisThickness = 1.5f / camera.zoom;
        float gridThickness = 0.5f / camera.zoom;

        // Draw Main Axes
        DrawLineEx(Vector2{ (float)-gridSize, 0.0f }, Vector2{ (float)gridSize, 0.0f }, axisThickness, gridColor); // X Axis
        DrawLineEx(Vector2{ 0.0f, (float)-gridSize }, Vector2{ 0.0f, (float)gridSize }, axisThickness, gridColor); // Y Axis

        // Draw Grid Lines
        for (int i = 1; i <= gridSize; i++)
        {
            // Vertical lines in positive X direction (+1, +2, ...)
            DrawLineEx(Vector2{ (float)gridSpacing * i, (float)-gridSize }, Vector2{ (float)gridSpacing * i, (float)gridSize }, gridThickness, gridColor);
            // Vertical lines in negative X direction (-1, -2, ...)
            DrawLineEx(Vector2{ (float)-gridSpacing * i, (float)-gridSize }, Vector2{ (float)-gridSpacing * i, (float)gridSize }, gridThickness, gridColor);
            // Horizontal lines in positive Y direction (+1, +2, ...)
            DrawLineEx(Vector2{ (float)-gridSize, (float)gridSpacing * i }, Vector2{ (float)gridSize, (float)gridSpacing * i }, gridThickness, gridColor);
            // Horizontal lines in negative Y direction (-1, -2, ...)
            DrawLineEx(Vector2{ (float)-gridSize, (float)-gridSpacing * i }, Vector2{ (float)-gridSize, (float)-gridSpacing * i }, gridThickness, gridColor);
        }


        // --- Layer 1: LIDAR Points ('DotsArray') ---
        for (int i = 0; i < DotsIndex; i++) // 'DotsIndex' = valid point count
        {
            Vector2 pointPos = { (float)DotsArray[i].x, (float)DotsArray[i].y * -1.0f }; // Flip Y axis
            DrawCircleV(pointPos, 2.0f / camera.zoom, GRAY);; // Draw very small gray circle
        }

        // --- Layer 2: RANSAC Lines ('LinesHasFound') ---
        for (int i = 0; i < LinesFoundIndex; i++) // 'LinesFoundIndex' = found line count
        {
            Line l = LinesHasFound[i];

            // Draw segment if endpoints exist (calculated by PCA)
            if ((fabs(l.startPoint.x - l.endPoint.x) > 1e-6) || (fabs(l.startPoint.y - l.endPoint.y) > 1e-6))
            {
                Vector2 a = { (float)l.startPoint.x, (float)(l.startPoint.y * -1.0f) };
                Vector2 b = { (float)l.endPoint.x,   (float)(l.endPoint.y * -1.0f) };
                DrawLineEx(a, b, 1.5f / camera.zoom, BLUE);
            }
            else
            {
                // If segment ends don't exist, draw with infinite line approach
                if (fabs(l.B) > 0.0001) // Sloped or horizontal line
                {
                    float x1 = -15.0f, y1 = (float)((-l.C - l.A * x1) / l.B);
                    float x2 = 15.0f, y2 = (float)((-l.C - l.A * x2) / l.B);
                    DrawLineEx(Vector2{ x1, y1 * -1.0f }, Vector2{ x2, y2 * -1.0f }, 1.5f / camera.zoom, BLUE);
                }
                else if (fabs(l.A) > 0.0001) // Vertical line
                {
                    float x = (float)(-l.C / l.A);
                    DrawLineEx(Vector2{ x,  15.0f * -1.0f }, Vector2{ x, -15.0f * -1.0f }, 1.5f / camera.zoom, BLUE);
                }
            }
        }

        // --- Layer 3: Intersection Points ('validIntersections') ---
        for (int i = 0; i < validIntersectionCount; i++) // 'validIntersectionCount' = found intersection count
        {
            Intersection inter = validIntersections[i];
            Vector2 pointPosWorld = { (float)inter.x, (float)inter.y * -1.0f }; // World coordinate of intersection (Y flipped!)

            if (inter.IntersectionAngle >= angleThreshold) // If angle above or equal to threshold (Highlight)
            {
                // Draw Green circle and Yellow line
                DrawCircleV(pointPosWorld, 3.0f / camera.zoom, GREEN); // Draw green circle
                DrawLineEx(Vector2{ 0.0f, 0.0f }, pointPosWorld, axisThickness, YELLOW); // Yellow line to origin


                Vector2 pointPosScreen = GetWorldToScreen2D(pointPosWorld, camera); // Screen coordinate of intersection

                char angleText[32]; // Prepare angle text
                sprintf(angleText, "%.1fdeg", inter.IntersectionAngle); // Angle text


                char distText[32]; // Prepare distance text 
                sprintf(distText, "%.2fm", inter.DistanceToRobot); // Distance text


                DrawText(angleText, (int)pointPosScreen.x + 8, (int)pointPosScreen.y - 12, 20, GREEN); // Draw angle text right (+8px) and top (-12px) of pixel position in GREEN.

                DrawText(distText, (int)pointPosScreen.x + 8, (int)pointPosScreen.y + 2, 20, YELLOW); // Draw distance text right (+8px) and bottom (+2px) of pixel position in YELLOW.
            }
            else // If angle below threshold
            { // Draw red circle
                DrawCircleV(pointPosWorld, 2.0f / camera.zoom, RED);
            }
        }

        // Robot Center ---
        DrawCircle(0, 0, 2.0f / camera.zoom, WHITE); // White circle at (0,0)
        EndMode2D();                           // End camera mode
        DrawText("LIDAR Visualizer", 10, 10, 20, RAYWHITE); // Title
        DrawFPS(screenWidth - 90, 10); // FPS display
        DrawText("RightClick+Drag: Pan | Wheel: Zoom", 10, 35, 10, GRAY); // Control tips

        // Print Angle and Distance info only for intersections exceeding 'angleThreshold'
        int text_y_offset = 60;
        for (int i = 0; i < validIntersectionCount; i++)
        {
            Intersection inter = validIntersections[i];
            if (inter.IntersectionAngle >= angleThreshold)
            {
                char textBuffer[128];
                sprintf(textBuffer, "Intersection %d (Green): Angle: %.1f deg | Distance: %.2f m", i, inter.IntersectionAngle, inter.DistanceToRobot);
                DrawText(textBuffer, 15, text_y_offset, 10, GREEN);
                text_y_offset += 20;
            }
        }


        EndDrawing();                          // Push drawing to screen
    } // Main 'while' loop finished

    CloseWindow();                         // Close Raylib

    free(DotsArray); // Free memory allocated for DotsArray
    return 0;
} // main finished



// End of program