/*
 * ============================================================================
 * SYSTÈME DE DÉTECTION DE COLLISION POUR ESSAIM AUTONOME (UAV)
 * École des Sciences de l'Information — Programmation Avancée en C
 * Pr. Tarik HOUICHIME
 * ============================================================================
 *
 * Architecture : Tri par axe dominant + balayage linéaire (Sort & Sweep)
 * Complexité   : O(N log N) — garanti sans indexation par crochets
 * Auteur       : Ingénieur Système — Module de Sécurité UAV
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <float.h>

/* ============================================================================
 * SECTION 1 — DÉFINITION DE LA STRUCTURE HÉTÉROGÈNE
 * Chaque drone est représenté par son identifiant et ses coordonnées 3D.
 * ============================================================================ */

typedef struct {
    int   id;   /* Identifiant unique du drone (0 à N-1)      */
    float x;    /* Coordonnée sur l'axe horizontal Est-Ouest   */
    float y;    /* Coordonnée sur l'axe horizontal Nord-Sud    */
    float z;    /* Altitude (axe vertical)                     */
} Drone;

/* ============================================================================
 * SECTION 2 — COMPARATEUR POUR LE TRI RAPIDE (qsort)
 * Trie les drones par coordonnée X croissante.
 * C'est l'axe dominant du Sort & Sweep : les drones proches en X
 * sont des candidats potentiels à la collision.
 * ============================================================================ */

int comparer_par_x(const void *a, const void *b) {
    /*
     * Cast des pointeurs génériques vers Drone*.
     * Utilisation de l'arithmétique de pointeurs implicite via déréférencement.
     */
    const Drone *da = (const Drone *)a;
    const Drone *db = (const Drone *)b;

    if (da->x < db->x) return -1;
    if (da->x > db->x) return  1;
    return 0;
}

/* ============================================================================
 * SECTION 3 — CALCUL DE LA DISTANCE EUCLIDIENNE 3D
 * d(A,B) = sqrt((xB-xA)^2 + (yB-yA)^2 + (zB-zA)^2)
 * On compare les distances au carré pour éviter sqrt() inutiles.
 * ============================================================================ */

float distance_carree(const Drone *a, const Drone *b) {
    float dx = b->x - a->x;
    float dy = b->y - a->y;
    float dz = b->z - a->z;
    return dx*dx + dy*dy + dz*dz;
}

/* ============================================================================
 * SECTION 4 — ALGORITHME SORT & SWEEP OPTIMISÉ
 *
 * Principe :
 *   1. Trier les drones par X en O(N log N)
 *   2. Pour chaque drone i, ne comparer qu'avec les drones j suivants
 *      tant que |x_j - x_i| < distance_min_courante
 *   3. Dès que l'écart X seul dépasse la distance minimale, inutile
 *      d'aller plus loin (propriété de l'ordre sur X)
 *
 * Résultat : complexité pratique O(N log N + K) où K << N²
 * ============================================================================ */

void trouver_paire_la_plus_proche(
        Drone *essaim,         /* Pointeur vers le tableau de drones     */
        int    n,              /* Nombre total de drones                 */
        int   *id_drone_1,     /* [sortie] ID du premier drone           */
        int   *id_drone_2,     /* [sortie] ID du second drone            */
        float *distance_min)   /* [sortie] Distance minimale trouvée     */
{
    /*
     * --- Étape 1 : Tri par axe X ---
     * On utilise qsort de la bibliothèque standard.
     * Complexité : O(N log N)
     */
    qsort(essaim, (size_t)n, sizeof(Drone), comparer_par_x);

    /*
     * --- Initialisation ---
     * On commence avec une distance infinie puis on affine.
     */
    float   dist_min_carree = FLT_MAX;
    Drone  *meilleur_a      = NULL;
    Drone  *meilleur_b      = NULL;

    /*
     * --- Étape 2 : Balayage linéaire avec fenêtre glissante ---
     *
     * Pointeur i : drone courant (balayage de gauche à droite sur X)
     * Pointeur j : drone candidat (toujours à droite de i dans le tri)
     *
     * INTERDICTION DES CROCHETS : navigation exclusive par arithmétique
     * de pointeurs. (essaim + i) équivaut à &essaim[i] mais respecte
     * la contrainte du cahier des charges.
     */
    int i, j;
    for (i = 0; i < n - 1; i++) {

        Drone *drone_i = essaim + i;   /* Pointeur vers le drone i */

        for (j = i + 1; j < n; j++) {

            Drone *drone_j = essaim + j;   /* Pointeur vers le drone j */

            /*
             * Pruning sur l'axe X :
             * Si l'écart en X seul est supérieur ou égal à la distance
             * minimale courante, tous les drones suivants (triés par X
             * croissant) auront un écart encore plus grand.
             * On sort immédiatement de la boucle interne.
             */
            float delta_x = drone_j->x - drone_i->x;
            if (delta_x * delta_x >= dist_min_carree) {
                break;  /* Optimisation clé : coupe la fenêtre */
            }

            /*
             * Calcul de la distance euclidienne au carré (sans sqrt).
             * On compare des carrés pour éviter une opération coûteuse.
             */
            float d2 = distance_carree(drone_i, drone_j);

            if (d2 < dist_min_carree) {
                dist_min_carree = d2;
                meilleur_a      = drone_i;
                meilleur_b      = drone_j;
            }
        }
    }

    /*
     * --- Étape 3 : Restitution des résultats ---
     * On applique sqrt() une seule et unique fois sur le résultat final.
     */
    *id_drone_1  = meilleur_a ? meilleur_a->id : -1;
    *id_drone_2  = meilleur_b ? meilleur_b->id : -1;
    *distance_min = (dist_min_carree < FLT_MAX) ? sqrtf(dist_min_carree) : -1.0f;
}

/* ============================================================================
 * SECTION 5 — INITIALISATION DE L'ESSAIM (SIMULATION DES CAPTEURS RADAR)
 * Génère N drones avec des coordonnées aléatoires dans un cube [0, 1000]³.
 * Navigation exclusive par arithmétique de pointeurs.
 * ============================================================================ */

void initialiser_essaim(Drone *essaim, int n) {
    srand((unsigned int)time(NULL));

    Drone *ptr = essaim;           /* Pointeur courant — début du tableau */
    Drone *fin = essaim + n;       /* Sentinelle — fin du tableau         */

    int identifiant = 0;

    while (ptr < fin) {
        ptr->id = identifiant;
        ptr->x  = (float)(rand() % 100000) / 100.0f;   /* 0.0 à 999.99 m */
        ptr->y  = (float)(rand() % 100000) / 100.0f;
        ptr->z  = (float)(rand() % 100000) / 100.0f;

        ptr++;           /* Avance d'un bloc sizeof(Drone) en mémoire */
        identifiant++;
    }
}

/* ============================================================================
 * SECTION 6 — POINT D'ENTRÉE PRINCIPAL
 * Orchestration complète : allocation, initialisation, détection, libération.
 * ============================================================================ */

int main(void) {

    const int N = 10000;   /* Taille de l'essaim */

    printf("==========================================================\n");
    printf("  SYSTÈME DE DÉTECTION DE COLLISION — ESSAIM UAV\n");
    printf("  N = %d drones | Architecture Sort & Sweep\n", N);
    printf("==========================================================\n\n");

    /* ------------------------------------------------------------------
     * Allocation dynamique sur le tas (heap) — un bloc continu de RAM
     * Arithmétique : sizeof(Drone) * N octets réservés
     * ------------------------------------------------------------------ */
    Drone *essaim = (Drone *)malloc((size_t)N * sizeof(Drone));
    if (essaim == NULL) {
        fprintf(stderr, "[ERREUR CRITIQUE] Échec malloc — mémoire insuffisante.\n");
        return EXIT_FAILURE;
    }

    printf("[1/4] Allocation mémoire : %zu octets réservés sur le tas.\n",
           (size_t)N * sizeof(Drone));

    /* Initialisation des drones via simulation radar */
    initialiser_essaim(essaim, N);
    printf("[2/4] Initialisation de l'essaim terminée.\n");

    /* ------------------------------------------------------------------
     * Mesure du temps d'exécution pour validation des performances
     * ------------------------------------------------------------------ */
    clock_t t_debut = clock();

    int   id1, id2;
    float d_min;

    trouver_paire_la_plus_proche(essaim, N, &id1, &id2, &d_min);

    clock_t t_fin = clock();
    double  duree = (double)(t_fin - t_debut) / CLOCKS_PER_SEC * 1000.0;

    printf("[3/4] Analyse terminée en %.3f ms.\n", duree);

    /* ------------------------------------------------------------------
     * Rapport de sécurité : identification de la paire critique
     * ------------------------------------------------------------------ */
    printf("\n--- RAPPORT DE SÉCURITÉ ---\n");

    if (id1 == -1) {
        printf("[ERREUR] Aucune paire détectée.\n");
    } else {
        /*
         * Accès aux drones par arithmétique de pointeurs.
         * On localise les drones résultats dans le tableau trié.
         * Note : après qsort, les indices originaux sont conservés dans id.
         */
        printf("  ⚠ ALERTE COLLISION IMMINENTE !\n");
        printf("  Drone A  : ID = %d\n", id1);
        printf("  Drone B  : ID = %d\n", id2);
        printf("  Distance : %.4f mètres\n", d_min);
        printf("  ACTION   : Manœuvre d'évitement déclenchée.\n");
    }

    printf("\n[4/4] Libération de la mémoire.\n");
    free(essaim);
    essaim = NULL;   /* Bonne pratique : neutralisation du pointeur */

    printf("==========================================================\n");
    printf("  Système arrêté proprement. Aucune fuite mémoire.\n");
    printf("==========================================================\n");

    return EXIT_SUCCESS;
}
